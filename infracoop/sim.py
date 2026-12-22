import math
import time

from . import link as L
from .geometry import EGO_DIMS, footprint_clearance, footprint_point_clearance, polygon_x_range, rect_corners
from .infra.edge import InfraEdge
from .link import Link
from .scenario import World, junction_polygons, lane_edges, surface_margin
from .vehicle.agent import VehicleAgent, VehicleParams

DT = 0.05
LIMITS = {
    "min_zone_clearance": ("work zone contact", 0.0, 1),
    "min_cone_gap": ("cone contact", 0.0, 1),
    "min_worker_gap": ("worker proximity", 0.5, 1),
    "min_oncoming_gap": ("oncoming collision", 0.0, 1),
    "min_edge_margin": ("off-road", 0.0, 1),
    "peak_lat_acc": ("lateral accel", 3.0, -1),
}
CRASH = {
    "min_edge_margin": ("curb impact", 0.0),
    "min_zone_clearance": ("work zone impact", 0.0),
    "min_oncoming_gap": ("oncoming collision", 0.0),
    "min_worker_gap": ("worker struck", 0.0),
}


class Simulation:
    def __init__(self, sc, infra_addr=None, vehicle_bind=("127.0.0.1", 0), planner_params=None):
        self.sc = sc
        self.t = 0.0
        self.log = []
        self.timeline = []
        self.world = World(sc)
        self._last_notice = (None, -math.inf)
        self.infra = None
        self.infra_link = None
        if infra_addr is None:
            self.infra_link = Link("INFRA", ("127.0.0.1", 0))
            self.infra = InfraEdge(sc, self.infra_link, planner_params, events=self._event)
            infra_addr = self.infra_link.addr
        self.veh_link = Link("VEH", vehicle_bind, recorder=self._record)
        vp = VehicleParams()
        if self.infra is None:
            vp.response_timeout = 2.0
        self.vehicle = VehicleAgent(sc, self.veh_link, infra_addr, events=self._event, params=vp)
        edges = lane_edges(sc["road"])
        self.center_line = edges[2]
        self.road_edges = (edges[0], edges[4])
        self.junctions = junction_polygons(sc["road"])
        self.crash = None
        self.prev_yaw = None
        self.metrics = {"min_zone_clearance": math.inf, "min_oncoming_gap": math.inf, "min_worker_gap": math.inf,
                        "min_cone_gap": math.inf, "min_edge_margin": math.inf, "peak_lat_acc": 0.0,
                        "states": [], "hold_time": 0.0, "encroach_time": 0.0}
        self.violations = {}

    def _event(self, t, who, text):
        self.log.append({"t": t, "who": who, "type": "EVENT", "text": text, "lost": False})

    def _record(self, name, direction, msg):
        kind = msg.get("type")
        if kind in L.QUIET:
            return
        if kind == L.HAZARD_NOTICE and direction == "RX":
            key = (len(msg.get("objects", [])), len(msg.get("alerts", [])))
            if key == self._last_notice[0] and msg["t"] - self._last_notice[1] < 5.0:
                return
            self._last_notice = (key, msg["t"])
        arrow = "V→I" if direction.startswith("TX") else "I→V"
        self.log.append({"t": msg.get("t", self.t), "who": arrow, "type": kind, "text": L.summarize(msg),
                         "lost": direction.endswith("LOST")})

    @property
    def finished(self):
        return self.crash is not None or self.t >= self.sc["duration"]

    def step(self):
        if self.crash is not None:
            return
        v = self.vehicle
        self.world.update(self.t, v.ego.x)
        self.veh_link.up = self.world.link_up(self.t)
        sent = self.veh_link.tx
        v.sense(self.sc["zones"])
        v.tick(self.t, DT)
        if self.infra is not None:
            replied = self.infra_link.tx
            if self.veh_link.tx > sent:
                self.infra.poll(0.05)
            wait = 0.05 if self.infra_link.tx > replied else 0.0
        else:
            wait = 0.0
        for msg, _ in self.veh_link.recv(wait):
            v.on_message(msg)
        self._measure()
        self.t = round(self.t + DT, 6)

    def _flag(self, kind, bad, e):
        if bad and kind not in self.violations:
            self.violations[kind] = (e.x, e.y, self.t)
            self._event(self.t, "SAFETY", "%s violation at x=%.1f" % (LIMITS[kind][0], e.x))

    def _measure(self):
        m, e = self.metrics, self.vehicle.ego
        if not m["states"] or m["states"][-1] != self.vehicle.state:
            m["states"].append(self.vehicle.state)
            self.timeline.append((self.t, self.vehicle.state))
        if self.vehicle.state == "HOLD":
            m["hold_time"] += DT
        for z in self.sc["zones"]:
            x0, x1 = polygon_x_range(z["polygon"])
            if x0 - 8.0 < e.x < x1 + 8.0:
                m["min_zone_clearance"] = min(m["min_zone_clearance"], footprint_clearance(e.x, e.y, e.yaw, z["polygon"]))
        if e.y + EGO_DIMS.width / 2.0 > self.center_line:
            m["encroach_time"] += DT
        for o in self.world.vehicles(self.t):
            if abs(o["y"] - e.y) < (EGO_DIMS.width + o["width"]) / 2.0:
                gap = abs(o["x"] - e.x) - (EGO_DIMS.length + o["length"]) / 2.0
                m["min_oncoming_gap"] = min(m["min_oncoming_gap"], gap)
        for w in self.world.workers(self.t):
            m["min_worker_gap"] = min(m["min_worker_gap"],
                                      footprint_point_clearance(e.x, e.y, e.yaw, w["x"], w["y"]) - w["radius"])
        for c in self.world.cones():
            if abs(c["x"] - e.x) < 10.0:
                m["min_cone_gap"] = min(m["min_cone_gap"],
                                        footprint_point_clearance(e.x, e.y, e.yaw, c["x"], c["y"]) - c["radius"])
        m["min_edge_margin"] = min([m["min_edge_margin"]] + [surface_margin(cx, cy, self.sc["road"], self.junctions)
                                                              for cx, cy in rect_corners(e.x, e.y, e.yaw, EGO_DIMS.length,
                                                                                         EGO_DIMS.width)])
        if self.prev_yaw is not None and e.v > 1.0:
            m["peak_lat_acc"] = max(m["peak_lat_acc"], abs(e.yaw - self.prev_yaw) / DT * e.v)
        self.prev_yaw = e.yaw
        for kind, (_, limit, sign) in LIMITS.items():
            val = m[kind]
            if val not in (math.inf, -math.inf):
                self._flag(kind, val * sign < limit * sign, e)
        for kind, (label, limit) in CRASH.items():
            if self.crash is None and m[kind] < limit:
                self.crash = {"kind": kind, "label": label, "t": self.t, "x": e.x, "y": e.y}
                e.v = 0.0
                self._event(self.t, "SAFETY", "COLLISION - %s at x=%.1f, simulation stopped" % (label, e.x))

    def run(self, until=None, pace=None):
        end = until if until is not None else self.sc["duration"]
        start = time.perf_counter()
        while self.t < end and self.crash is None:
            self.step()
            if pace:
                lag = start + self.t / pace - time.perf_counter()
                if lag > 0:
                    time.sleep(lag)
        return self.summary()

    def summary(self):
        v, m = self.vehicle, self.metrics
        return {"scenario": self.sc["key"], "t": round(self.t, 2), "final_state": v.state, "x": round(v.ego.x, 2),
                "y": round(v.ego.y, 2), "completed": v.completed, "mrm": v.mrm_count, "cancelled": v.cancelled,
                "mrm_reason": v.mrm_reason, "min_zone_clearance": round(m["min_zone_clearance"], 2) if m["min_zone_clearance"] < math.inf else None,
                "min_oncoming_gap": round(m["min_oncoming_gap"], 2) if m["min_oncoming_gap"] < math.inf else None,
                "min_worker_gap": round(m["min_worker_gap"], 2) if m["min_worker_gap"] < math.inf else None,
                "min_cone_gap": round(m["min_cone_gap"], 2) if m["min_cone_gap"] < math.inf else None,
                "min_edge_margin": round(m["min_edge_margin"], 2),
                "peak_lat_acc": round(m["peak_lat_acc"], 2),
                "violations": sorted(self.violations),
                "crash": self.crash["label"] if self.crash else None,
                "hold_time": round(m["hold_time"], 1), "encroach_time": round(m["encroach_time"], 1),
                "states": m["states"]}

    def close(self):
        self.veh_link.close()
        if self.infra_link:
            self.infra_link.close()
