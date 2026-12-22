import math
from dataclasses import dataclass, field

FEATURES = {
    "road_boundary": "Map Road Boundary",
    "drivable_space": "Infra Drivable Space",
    "oncoming_prediction": "Oncoming Prediction",
    "dynamics_limits": "Dynamics Limits",
    "candidate_fusion": "Candidate Fusion",
}


def all_features():
    return {k: True for k in FEATURES}

from ..geometry import (EGO_DIMS, curvature_series, footprint_clearance, footprint_point_clearance, headings,
                        polygon_x_range, shift_profile)
from ..geometry import point_in_polygon, rect_corners
from ..scenario import junction_polygons, lane_edges


@dataclass
class PlannerParams:
    offsets: tuple = tuple(round(s * (1.75 + 0.25 * k), 2) for s in (1, -1) for k in range(14))
    lengths: tuple = (8.0, 10.0, 13.0, 16.0, 20.0, 25.0, 30.0)
    trims: tuple = (0.0, 6.0)
    step: float = 1.0
    front_margin: float = 3.0
    rear_margin: float = 4.0
    tail: float = 25.0
    static_margin: float = 0.3
    worker_margin: float = 1.2
    edge_margin: float = 0.1
    perceived_edge_margin: float = 0.3
    v_avoid: float = 5.5
    v_min: float = 2.5
    accel: float = 1.0
    lat_acc_max: float = 2.5
    curv_max: float = 0.22
    long_gap: float = 8.0
    time_headway: float = 1.5
    lat_gap: float = 0.4
    temperature: float = 0.06
    hold_distance: float = 16.0
    commit_distance: float = 2.0
    w_offset: float = 1.0
    w_comfort: float = 0.7
    w_clear: float = 0.5
    w_length: float = 0.2
    w_encroach: float = 0.6
    w_time: float = 0.8
    features: dict = field(default_factory=all_features)

    def on(self, name):
        return self.features.get(name, True)


@dataclass
class Candidate:
    offset: float
    length: float
    trim: float
    pts: list
    vmax: float = 0.0
    fails: set = field(default_factory=set)
    clearance: float = 0.0
    peak_lat: float = 0.0
    encroach: float = 0.0
    cost: float = math.inf
    blockers: set = field(default_factory=set)

    @property
    def ok(self):
        return not self.fails


class AvoidancePlanner:
    def __init__(self, road, params=None, dims=EGO_DIMS):
        self.road = road
        self.p = params or PlannerParams()
        self.dims = dims
        self.edges = lane_edges(road)
        self.free = junction_polygons(road)

    def _inside(self, x, y, yaw):
        p, hw = self.p, self.dims.width / 2.0
        right_edge, left_edge = self.edges[0], self.edges[4]
        m = p.edge_margin if p.on("road_boundary") else p.perceived_edge_margin
        if y - hw >= right_edge + m and y + hw <= left_edge - m:
            return True
        if not (p.on("drivable_space") and self.free):
            return False
        pts = rect_corners(x, y, yaw, self.dims.length + 2 * p.edge_margin, self.dims.width + 2 * p.edge_margin)
        pts += [((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0) for a, b in zip(pts, pts[1:] + pts[:1])]
        for qx, qy in pts:
            if right_edge <= qy <= left_edge:
                continue
            if not any(j["x0"] <= qx <= j["x1"] and point_in_polygon(qx, qy, j["polygon"]) for j in self.free):
                return False
        return True

    def visible(self, objects):
        p = self.p
        out = []
        for o in objects:
            if o["kind"] == "VEHICLE" and not p.on("oncoming_prediction"):
                continue
            if o["kind"] in ("CONE", "WORKER") and not p.on("drivable_space"):
                continue
            out.append(o)
        return out

    def disabled(self):
        return [k for k in FEATURES if not self.p.on(k)]

    def target_zone(self, ego, zones):
        ahead = []
        for z in zones:
            x0, x1 = polygon_x_range(z["polygon"])
            if x1 + self.dims.length / 2.0 > ego["x"]:
                ahead.append((x0, x1, z))
        return min(ahead, key=lambda item: item[0]) if ahead else None

    def hold_x(self, zone_x0):
        return zone_x0 - self.p.hold_distance - self.dims.length / 2.0

    def commit_x(self, zone_x0):
        return zone_x0 - self.p.commit_distance - self.dims.length / 2.0

    def _speed_time(self, xs, x0, v0, vmax=None):
        p = self.p
        vmax = vmax or p.v_avoid
        pts_v, pts_t = [], []
        t, prev_v, prev_x = 0.0, None, None
        for x in xs:
            d = max(0.0, x - x0)
            v = vmax if v0 >= vmax else min(vmax, math.sqrt(v0 * v0 + 2.0 * p.accel * d))
            if prev_v is not None:
                t += (x - prev_x) / max(0.5 * (v + prev_v), 0.3)
            pts_v.append(v)
            pts_t.append(t)
            prev_v, prev_x = v, x
        return pts_v, pts_t

    def _build(self, ego, x0z, x1z, offset, length, trim=0.0):
        p = self.p
        lane_y = self.road["ego_lane_y"]
        lead = max(1.0, ego["v"] * 0.8)
        xs = max(ego["x"] + lead, x0z + trim - p.front_margin - length)
        xf = xs + length
        xb = max(x1z - trim + p.rear_margin + self.dims.length / 2.0, xf + 1.0)
        xe = xb + length
        segs = [(xs, xf, ego["y"], offset), (xb, xe, offset, lane_y)]
        xs_list = []
        x = ego["x"]
        while x <= xe + p.tail:
            xs_list.append(x)
            x += p.step
        ys = [shift_profile(x, segs, ego["y"]) for x in xs_list]
        vmax = self._curve_speed(list(zip(xs_list, ys)))
        vs, ts = self._speed_time(xs_list, ego["x"], ego["v"], vmax)
        return [(x, y, v, t) for x, y, v, t in zip(xs_list, ys, vs, ts)], vmax

    def _curve_speed(self, pts):
        p = self.p
        if not p.on("dynamics_limits"):
            return p.v_avoid
        kmax = max(curvature_series(pts) or [0.0])
        if kmax < 1e-6:
            return p.v_avoid
        return max(p.v_min, min(p.v_avoid, math.sqrt(0.95 * p.lat_acc_max / kmax)))

    def check(self, pts, zones, objects, t_now, relax=1.0, fast=False):
        p, dims = self.p, self.dims
        objects = self.visible(objects)
        dyn_on, edge_on = p.on("dynamics_limits"), p.on("road_boundary") or p.on("drivable_space")
        fails, blockers = set(), set()
        right_edge, _, center_line, _, left_edge = self.edges
        hw = dims.width / 2.0
        yaws = headings(pts)
        curv = curvature_series(pts)
        peak_lat = 0.0
        for (x, y, v, _), k, yaw in zip(pts, curv, yaws):
            if dyn_on and k > p.curv_max:
                fails.add("CURVATURE")
            peak_lat = max(peak_lat, v * v * k)
            if edge_on and "EDGE" not in fails and not self._inside(x, y, yaw):
                fails.add("EDGE")
        if dyn_on and peak_lat > p.lat_acc_max:
            fails.add("COMFORT")
        clearance = obstacle = math.inf
        if fast and fails:
            return fails, blockers, clearance, peak_lat
        near = [o for o in objects if o["kind"] in ("WORKER", "CONE")]
        r, reach = dims.circle_radius, dims.length / 3.0
        boxes = []
        for z in zones:
            zys = [q[1] for q in z["polygon"]]
            boxes.append(polygon_x_range(z["polygon"]) + (min(zys), max(zys), z["polygon"]))
        movers = [o for o in objects if o["kind"] == "VEHICLE"]
        for (x, y, v, t), yaw in zip(pts, yaws):
            for zx0, zx1, zy0, zy1, poly in boxes:
                if x < zx0 - 6.0 or x > zx1 + 6.0:
                    continue
                gap_y = max(zy0 - y, y - zy1, 0.0) - r - reach * abs(math.sin(yaw))
                if gap_y > 1.2:
                    continue
                clearance = min(clearance, footprint_clearance(x, y, yaw, poly, dims))
            for o in near:
                if abs(o["x"] - x) > 8.0:
                    continue
                if o["kind"] == "WORKER":
                    gap = footprint_point_clearance(x, y, yaw, o["x"], o["y"], dims) - o["radius"]
                    if gap < p.worker_margin * relax:
                        fails.add("WORKER")
                        blockers.add(o["id"])
                elif o["kind"] == "CONE":
                    gap = footprint_point_clearance(x, y, yaw, o["x"], o["y"], dims) - o["radius"]
                    obstacle = min(obstacle, gap)
        if clearance < p.static_margin:
            fails.add("ZONE")
        if obstacle < p.static_margin:
            fails.add("OBSTACLE")
        clearance = min(clearance, obstacle)
        if fast and fails - {"WORKER"}:
            return fails, blockers, clearance, peak_lat
        for x, y, v, t in pts:
            if y + hw <= center_line:
                continue
            for o in movers:
                ox = o["x"] + o["vx"] * t
                base = (dims.length + o["length"]) / 2.0
                if ox >= x:
                    need = base + (p.long_gap + max(0.0, v - o["vx"]) * p.time_headway) * relax
                else:
                    need = base + 2.0
                if abs(ox - x) < need and abs(o["y"] - y) < (dims.width + o["width"]) / 2.0 + p.lat_gap:
                    fails.add("ONCOMING")
                    blockers.add(o["id"])
        return fails, blockers, clearance, peak_lat

    def _encroach(self, pts):
        center_line = self.edges[2]
        hw = self.dims.width / 2.0
        return sum(1 for x, y, _, _ in pts if y + hw > center_line) * self.p.step

    def _cost(self, c):
        p = self.p
        mags = [abs(o) for o in p.offsets]
        omin, omax = min(mags), max(mags)
        lmin, lmax = min(p.lengths), max(p.lengths)
        w_comfort = p.w_comfort if p.on("dynamics_limits") else 0.0
        return (p.w_offset * (abs(c.offset) - omin) / max(omax - omin, 1e-6)
                + w_comfort * c.peak_lat / p.lat_acc_max
                + p.w_encroach * c.encroach / 50.0
                + p.w_time * (p.v_avoid - c.vmax) / max(p.v_avoid - p.v_min, 1e-6)
                + p.w_clear * math.exp(-min(c.clearance, 2.0) / 0.4)
                + p.w_length * (c.length - lmin) / max(lmax - lmin, 1e-6))

    def _fuse(self, feasible):
        lane_y = self.road["ego_lane_y"]
        sides = {}
        cmin = min(c.cost for c in feasible)
        for c in feasible:
            w = math.exp(-(c.cost - cmin) / self.p.temperature)
            sides.setdefault(c.offset >= lane_y, []).append((w, c))
        group = max(sides.values(), key=lambda g: sum(w for w, _ in g))
        n = max(len(c.pts) for _, c in group)
        longest = max((c for _, c in group), key=lambda c: len(c.pts))
        wsum = sum(w for w, _ in group)
        fused = []
        for idx in range(n):
            y = 0.0
            for w, c in group:
                y += w * (c.pts[idx][1] if idx < len(c.pts) else c.pts[-1][1])
            fused.append((longest.pts[idx][0], y / wsum))
        vmax = min(c.vmax for _, c in group)
        vs, ts = self._speed_time([q[0] for q in fused], self._ego["x"], self._ego["v"], vmax)
        return [(x, y, v, t) for (x, y), v, t in zip(fused, vs, ts)], group, vmax

    def plan(self, ego, zones, objects, t_now):
        p = self.p
        self._ego = ego
        hit = self.target_zone(ego, zones)
        if hit is None:
            return {"status": "REJECT", "reason": "NO_ZONE"}, []
        x0z, x1z, zone = hit
        cands = []
        for offset in p.offsets:
            for length in p.lengths:
                for trim in p.trims:
                    pts, vmax = self._build(ego, x0z, x1z, offset, length, trim)
                    c = Candidate(offset, length, trim, pts, vmax)
                    c.fails, c.blockers, c.clearance, c.peak_lat = self.check(c.pts, zones, objects, t_now, fast=True)
                    c.encroach = self._encroach(c.pts)
                    if c.ok:
                        c.cost = self._cost(c)
                    cands.append(c)
        feasible = [c for c in cands if c.ok]
        base = {"zone_id": zone["id"], "hold_x": round(self.hold_x(x0z), 2), "commit_x": round(self.commit_x(x0z), 2),
                "n_candidates": len(cands), "n_feasible": len(feasible), "disabled": self.disabled()}
        if feasible:
            if p.on("candidate_fusion"):
                fused, group, fused_v = self._fuse(feasible)
                fails, _, clear, lat = self.check(fused, zones, objects, t_now)
            else:
                group, fails = [None], {"FUSION_OFF"}
            if fails:
                best = min(feasible, key=lambda c: c.cost)
                pts, fused_ok, clear, lat, vpath = best.pts, False, best.clearance, best.peak_lat, best.vmax
            else:
                pts, fused_ok, vpath = fused, True, fused_v
            out = dict(base, status="PATH", points=[[round(x, 2), round(y, 3), round(vpath, 2)] for x, y, _, _ in pts],
                       path_speed=round(vpath, 2),
                       fused=fused_ok, n_fused=len(group), clearance=round(clear, 2), peak_lat=round(lat, 2),
                       max_offset=round(max((pt[1] for pt in pts), key=abs), 2))
            return out, cands
        dyn = {"ONCOMING", "WORKER"}
        waitable = [c for c in cands if c.fails and c.fails <= dyn]
        if waitable:
            reasons = set().union(*(c.fails for c in waitable))
            blockers = set().union(*(c.blockers for c in waitable))
            reason = "WORKER" if "WORKER" in reasons else "ONCOMING"
            return dict(base, status="WAIT", reason=reason, retry_after=self._retry_after(ego, objects, blockers),
                        blockers=sorted(blockers)), cands
        reasons = sorted(set().union(*(c.fails for c in cands)))
        return dict(base, status="REJECT", reason="+".join(reasons) or "GEOMETRY"), cands

    def _retry_after(self, ego, objects, blockers):
        wait = 1.0
        for o in objects:
            if o["id"] not in blockers:
                continue
            if o["kind"] == "VEHICLE" and o["vx"] < -0.1:
                tail = o["x"] + o["length"] / 2.0
                wait = max(wait, (tail - (ego["x"] - 5.0)) / -o["vx"])
            else:
                wait = max(wait, 2.0)
        return round(min(wait, 6.0), 1)

    def recheck(self, pts, ego, zones, objects, t_now):
        remain = [pt for pt in pts if pt[0] >= ego["x"] - 1.0]
        if len(remain) < 3:
            return set(), set()
        xs = [pt[0] for pt in remain]
        vs, ts = self._speed_time(xs, ego["x"], ego["v"], min(pt[2] for pt in remain) if len(remain[0]) > 2 else None)
        series = [(x, y, v, t) for (x, y, _), v, t in zip(remain, vs, ts)]
        fails, blockers, _, _ = self.check(series, zones, objects, t_now, relax=0.7)
        return fails & {"WORKER", "ONCOMING", "ZONE", "OBSTACLE"}, blockers


def decimate(pts, every=5):
    out = pts[::every]
    if pts and out[-1] is not pts[-1]:
        out.append(pts[-1])
    return out
