import copy
import json
import math

from .geometry import polygon_x_range, signed_dist_polygon

ROAD = {
    "length": 340.0,
    "lane_width": 3.5,
    "shoulder": 0.5,
    "ego_lane_y": 0.0,
    "oncoming_lane_y": 3.5,
}

ZONE_POLYGON = [[118.0, -2.25], [128.0, 0.9], [166.0, 0.9], [174.0, -2.25]]

BASE = {
    "road": ROAD,
    "ego": {"x": 0.0, "y": 0.0, "v": 8.3, "cruise_v": 8.3},
    "rsu": {"x": 146.0, "y": 8.0, "comm_range": 300.0, "sense_from": 20.0, "sense_to": 280.0},
    "zones": [{"id": 1, "kind": "CONSTRUCTION", "polygon": ZONE_POLYGON}],
    "vehicles": [],
    "workers": [],
    "cones": [{"id": 301 + k, "x": x, "y": y, "radius": 0.25}
              for k, (x, y) in enumerate([(136.0, 1.3), (141.0, 1.6), (146.0, 1.75), (151.0, 1.6), (156.0, 1.3)])],
    "network": {"loss_after": None, "loss_until": None},
    "duration": 60.0,
}

SCENARIOS = {
    "S1": {
        "name": "Basic Avoidance",
        "desc": "The RSU broadcasts the work zone. On request it generates an avoidance path; the vehicle validates and follows it, then returns to its lane.",
    },
    "S2": {
        "name": "Oncoming Traffic Hold",
        "desc": "The infra camera sees oncoming vehicles hidden from the ego vehicle. Their timing conflicts with the lane encroachment, so the RSU issues a HOLD and sends the path once the traffic has passed.",
        "vehicles": [
            {"id": 101, "x": 230.0, "y": 3.5, "vx": -8.0, "length": 4.8, "width": 1.9},
            {"id": 102, "x": 292.0, "y": 3.5, "vx": -8.3, "length": 4.8, "width": 1.9},
            {"id": 103, "x": 338.0, "y": 3.5, "vx": -7.5, "length": 10.0, "width": 2.5},
        ],
        "duration": 70.0,
    },
    "S3": {
        "name": "V2I Link Loss -> MRM",
        "desc": "The V2I link drops after the hazard notice. No path arrives within the timeout, so the vehicle performs an MRM and stops in its own lane before the work zone.",
        "network": {"loss_after": 9.2, "loss_until": None},
        "duration": 40.0,
    },
    "S4": {
        "name": "Worker Intrusion -> Cancel",
        "desc": "A worker steps into the bypass corridor right after the maneuver starts. The RSU cancels the path, the vehicle stops in lane (MRM), then resumes once the corridor is clear.",
        "workers": [{"id": 201, "x": 140.0, "y": 2.7, "radius": 0.4, "trigger_ego_x": 94.0, "duration": 8.0}],
        "duration": 70.0,
    },
    "S5": {
        "name": "Intersection Drivable Space",
        "desc": "The work zone also blocks part of the oncoming lane, right opposite a T-junction on the north side. Inside the map road boundary the gap is too narrow, so the map-only plan is rejected and the vehicle stops (MRM). The RSU camera perceives the junction mouth as drivable space, which gives the few extra decimetres the bypass needs.",
        "road": dict(ROAD, junctions=[{"id": 1, "x": 152.0, "width": 12.0, "radius": 22.0, "depth": 34.0, "side": "N"}]),
        "zones": [{"id": 1, "kind": "CONSTRUCTION", "polygon": [[142.0, 1.2], [147.0, -1.3], [157.0, -1.3], [162.0, 1.2],
                                                                 [157.0, 3.2], [147.0, 3.2]]}],
        "rsu": {"x": 176.0, "y": 9.0, "comm_range": 300.0, "sense_from": 20.0, "sense_to": 280.0},
        "cones": [],
        "vehicles": [],
        "duration": 60.0,
    },
}


def build(key):
    sc = copy.deepcopy(BASE)
    sc.update(copy.deepcopy(SCENARIOS[key]))
    sc["key"] = key
    return sc


def load_file(path):
    with open(path, encoding="utf-8") as fp:
        user = json.load(fp)
    sc = copy.deepcopy(BASE)
    sc.update(user)
    sc.setdefault("key", "CUSTOM")
    sc.setdefault("name", path)
    sc.setdefault("desc", "")
    return sc


def junction_polygons(road, overlap=1.0, arc_steps=12):
    edges = lane_edges(road)
    out = []
    for j in road.get("junctions", []):
        sg = 1.0 if j.get("side", "S") == "N" else -1.0
        e = edges[4] if sg > 0 else edges[0]
        hw, r, cx = j["width"] / 2.0, j["radius"], j["x"]
        a0, a1 = cx - hw - r, cx + hw + r
        pts = [(a0, e - sg * overlap), (a0, e)]
        for k in range(1, arc_steps + 1):
            th = math.pi / 2.0 * (1.0 - k / arc_steps)
            pts.append((a0 + r * math.cos(th), e + sg * (r - r * math.sin(th))))
        pts += [(cx - hw, e + sg * j["depth"]), (cx + hw, e + sg * j["depth"])]
        for k in range(arc_steps + 1):
            th = math.pi - math.pi / 2.0 * k / arc_steps
            pts.append((a1 + r * math.cos(th), e + sg * (r - r * math.sin(th))))
        pts.append((a1, e - sg * overlap))
        out.append({"id": j["id"], "polygon": pts, "x0": a0, "x1": a1, "x": cx, "width": j["width"], "edge": e,
                    "side": sg, "depth": j["depth"], "radius": r})
    return out


def surface_margin(px, py, road, junctions):
    re, _, _, _, le = lane_edges(road)
    best = min(py - re, le - py)
    for j in junctions:
        if j["x0"] - 1.0 <= px <= j["x1"] + 1.0:
            best = max(best, -signed_dist_polygon(px, py, j["polygon"]))
    return best


def lane_edges(road):
    hw = road["lane_width"] / 2.0
    right = road["ego_lane_y"] - hw
    left = road["oncoming_lane_y"] + hw
    return right - road["shoulder"], right, road["ego_lane_y"] + hw, left, left + road["shoulder"]


class World:
    def __init__(self, sc):
        self.sc = sc
        self.worker_state = {w["id"]: {"on": False, "t_on": None, "done": False} for w in sc["workers"]}

    def update(self, t, ego_x):
        for w in self.sc["workers"]:
            st = self.worker_state[w["id"]]
            if not st["on"] and not st["done"] and ego_x >= w["trigger_ego_x"]:
                st["on"], st["t_on"] = True, t
            if st["on"] and t - st["t_on"] >= w["duration"]:
                st["on"], st["done"] = False, True

    def vehicles(self, t):
        out = []
        for v in self.sc["vehicles"]:
            out.append({"id": v["id"], "kind": "VEHICLE", "x": v["x"] + v["vx"] * t, "y": v["y"],
                        "vx": v["vx"], "length": v["length"], "width": v["width"]})
        return out

    def workers(self, t):
        out = []
        for w in self.sc["workers"]:
            if self.worker_state[w["id"]]["on"]:
                out.append({"id": w["id"], "kind": "WORKER", "x": w["x"], "y": w["y"], "vx": 0.0,
                            "radius": w["radius"]})
        return out

    def cones(self):
        return [{"id": c["id"], "kind": "CONE", "x": c["x"], "y": c["y"], "vx": 0.0, "radius": c["radius"]}
                for c in self.sc.get("cones", [])]

    def objects(self, t):
        return self.vehicles(t) + self.workers(t) + self.cones()

    def sensed(self, t):
        rsu = self.sc["rsu"]
        return [o for o in self.objects(t) if rsu["sense_from"] <= o["x"] <= rsu["sense_to"]]

    def link_up(self, t):
        net = self.sc["network"]
        if net.get("loss_after") is None or t < net["loss_after"]:
            return True
        return net.get("loss_until") is not None and t >= net["loss_until"]

    def zone_ranges(self):
        return [(z["id"],) + polygon_x_range(z["polygon"]) for z in self.sc["zones"]]


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])
