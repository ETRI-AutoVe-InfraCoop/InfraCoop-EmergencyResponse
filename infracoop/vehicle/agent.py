import math

from .. import link as L
from ..geometry import (EGO_DIMS, Path, curvature_series, footprint_clearance, headings, lane_path, polygon_x_range,
                        shift_profile)
from .control import EgoState, pure_pursuit, speed_command, step_bicycle

STATE_TEXT = {
    "CRUISE": "Cruise",
    "HAZARD_AWARE": "Hazard Aware",
    "REQUESTING": "Requesting Path",
    "HOLD": "Hold (Infra Order)",
    "AVOIDING": "Avoiding",
    "RETURNING": "Returning to Lane",
    "MRM": "MRM",
    "MRC": "MRC (Stopped)",
}


class VehicleParams:
    approach_v = 5.5
    aware_dist = 110.0
    request_dist = 60.0
    response_timeout = 1.0
    max_retries = 3
    infra_timeout = 3.0
    resume_period = 2.0
    hold_distance = 16.0
    commit_distance = 2.0
    min_path_clearance = 0.0
    max_path_curv = 0.3
    max_path_lat_acc = 3.5
    mrm_comf = 2.0
    mrm_max = 6.0
    status_period = 0.1
    sensor_range = 45.0


class VehicleAgent:
    def __init__(self, sc, link, infra_addr, events=None, params=None, dims=EGO_DIMS):
        self.sc = sc
        self.link = link
        self.infra_addr = infra_addr
        self.events = events or (lambda t, who, text: None)
        self.p = params or VehicleParams()
        self.dims = dims
        e = sc["ego"]
        self.ego = EgoState(e["x"], e["y"], 0.0, e["v"])
        self.cruise_v = e["cruise_v"]
        self.lane_y = sc["road"]["ego_lane_y"]
        self.road_end = sc["road"]["length"]
        self.path = lane_path(e["x"] - 20.0, self.road_end + 60.0, self.lane_y)
        self.state = "CRUISE"
        self.t = 0.0
        self.zones = []
        self.passed = set()
        self.infra_objects = []
        self.alerts = []
        self.last_notice_t = None
        self.req_id = 0
        self.req_t = None
        self.retries = 0
        self.next_req_t = None
        self.stop_x = None
        self.a_comf, self.a_max = 1.5, 3.0
        self.path_id = 0
        self.commit_x = None
        self.hold_x = None
        self.return_end_x = math.inf
        self.last_status_t = -math.inf
        self.mrm_reason = ""
        self.trace = []
        self.response = None
        self.path_rev = 0
        self.update_rejected = 0
        self.last_reject = None
        self.cancelled = 0
        self.mrm_count = 0
        self.completed = 0

    def _ev(self, text):
        self.events(self.t, "VEH", text)

    def _set(self, state, why=""):
        if state != self.state:
            self._ev("%s -> %s%s" % (STATE_TEXT[self.state], STATE_TEXT[state], (" : " + why) if why else ""))
            self.state = state

    def _send(self, msg):
        return self.link.send(dict(msg, t=round(self.t, 3)), self.infra_addr)

    def infra_alive(self):
        return self.last_notice_t is not None and self.t - self.last_notice_t <= self.p.infra_timeout

    def target_zone(self):
        best = None
        for z in self.zones:
            if z["id"] in self.passed:
                continue
            x0, x1 = polygon_x_range(z["polygon"])
            if best is None or x0 < best[0]:
                best = (x0, x1, z)
        return best

    def dist_to_zone(self):
        hit = self.target_zone()
        return None if hit is None else hit[0] - (self.ego.x + self.dims.length / 2.0)

    def sense(self, zones):
        if self.state != "CRUISE":
            return
        known = {z["id"] for z in self.zones}
        front = self.ego.x + self.dims.length / 2.0
        half = self.dims.width / 2.0 + 0.3
        for z in zones:
            if z["id"] in known or z["id"] in self.passed:
                continue
            x0, x1 = polygon_x_range(z["polygon"])
            ys = [q[1] for q in z["polygon"]]
            if x1 < front or x0 - front > self.p.sensor_range:
                continue
            if max(ys) < self.ego.y - half or min(ys) > self.ego.y + half:
                continue
            self.zones = self.zones + [z]
            self._ev("on-board sensor: obstacle %.0f m ahead, no V2I notice" % (x0 - front))
            self._mrm("ONBOARD_OBSTACLE")
            return

    def on_message(self, msg):
        kind = msg.get("type")
        if kind == L.HAZARD_NOTICE:
            if self.last_notice_t is None or not self.infra_alive():
                self._ev("hazard notice received (%d zone)" % len(msg["zones"]))
            self.last_notice_t = self.t
            self.zones = msg["zones"]
            self.infra_objects = msg.get("objects", [])
            self.alerts = msg.get("alerts", [])
        elif kind == L.AVOID_RESPONSE:
            self._on_response(msg)
        elif kind == L.AVOID_UPDATE:
            self._on_update(msg)
        elif kind == L.AVOID_CANCEL:
            self._on_cancel(msg)

    def _request(self, reason):
        self.req_id += 1
        self.req_t = self.t
        self._send({"type": L.AVOID_REQUEST, "req_id": self.req_id, "reason": reason, "ego": self.ego.as_dict(),
                    "dims": {"length": self.dims.length, "width": self.dims.width}})
        if self.state not in ("HOLD", "MRC"):
            self._set("REQUESTING")

    def _default_hold(self):
        hit = self.target_zone()
        return None if hit is None else hit[0] - self.p.hold_distance - self.dims.length / 2.0

    def _validate(self, msg):
        pts = msg.get("points") or []
        if len(pts) < 5:
            return "EMPTY"
        path = Path(pts)
        idx, dev = path.nearest(self.ego.x, self.ego.y)
        if dev > 1.5 or pts[0][0] > self.ego.x + 3.0:
            return "START_MISMATCH"
        curv = curvature_series(pts)
        if max(curv) > self.p.max_path_curv:
            return "CURVATURE"
        if max((pt[2] if len(pt) > 2 else self.p.approach_v) ** 2 * k for pt, k in zip(pts, curv)) > self.p.max_path_lat_acc:
            return "LATERAL_ACCEL"
        yaws = headings(pts)
        for z in self.zones:
            x0, x1 = polygon_x_range(z["polygon"])
            for (x, y, _), yaw in zip(pts, yaws):
                if x0 - 6.0 <= x <= x1 + 6.0 and footprint_clearance(x, y, yaw, z["polygon"], self.dims) < self.p.min_path_clearance:
                    return "ZONE_CLEARANCE"
        return None

    def _on_response(self, msg):
        if msg["req_id"] != self.req_id or self.req_t is None:
            return
        self.req_t = None
        self.response = msg
        st = msg["status"]
        if st == "PATH":
            why = self._validate(msg)
            if why:
                self._send({"type": L.AVOID_ACK, "path_id": msg["path_id"], "result": "REJECTED", "reason": why})
                self._ev("path validation failed (%s)" % why)
                self.last_reject = (msg, why)
                self.retries += 1
                self.next_req_t = self.t + (self.p.resume_period * 2.0 if self.state == "MRC" else 0.5)
                if self.state == "REQUESTING":
                    self.state = "HOLD"
                return
            self._send({"type": L.AVOID_ACK, "path_id": msg["path_id"], "result": "ACCEPTED"})
            self.last_reject = None
            self.path = Path(msg["points"], "AVOID", msg["path_id"])
            self.path_id = msg["path_id"]
            self.path_rev = 0
            self.commit_x = msg["commit_x"]
            self.return_end_x = max(pt[0] for pt in msg["points"] if abs(pt[1] - self.lane_y) > 0.02)
            self.stop_x = None
            self.retries = 0
            self._set("AVOIDING", "path %d validated" % msg["path_id"])
        elif st == "WAIT":
            self.hold_x = msg["hold_x"]
            self.stop_x = self.hold_x if self.stop_x is None else min(self.hold_x, self.stop_x)
            self.next_req_t = self.t + msg["retry_after"]
            self.retries = 0
            self._set("HOLD", "infra hold order (%s)" % msg["reason"])
        elif self.state == "MRC":
            self.next_req_t = self.t + self.p.resume_period
        else:
            self._mrm("INFRA_REJECT:" + msg.get("reason", ""))

    def _on_update(self, msg):
        if self.state != "AVOIDING" or msg["path_id"] != self.path_id:
            return
        why = self._validate(msg)
        if why:
            self.update_rejected += 1
            return
        self.response = msg
        self.path = Path(msg["points"], "AVOID", msg["path_id"])
        moved = [pt[0] for pt in msg["points"] if abs(pt[1] - self.lane_y) > 0.02]
        if moved:
            self.return_end_x = max(moved)
        self.path_rev = msg["rev"]

    def _on_cancel(self, msg):
        if self.state != "AVOIDING" or msg["path_id"] != self.path_id:
            return
        if self.ego.x >= self.commit_x:
            self._ev("cancel ignored - past commit point")
            return
        self.cancelled += 1
        self._mrm("INFRA_CANCEL:" + msg["reason"])

    def _mrm(self, reason):
        self.mrm_count += 1
        self.mrm_reason = reason
        v = self.ego.v
        hold = self._default_hold()
        reach = self.ego.x + v * v / (2.0 * self.p.mrm_comf) + 0.5
        hit = self.target_zone()
        limit = hit[0] - self.dims.length / 2.0 - 1.0 if hit else reach
        stop = max(hold if hold is not None else reach, reach)
        stop = min(stop, limit)
        self.stop_x = max(stop, self.ego.x)
        self.a_comf = max(self.p.mrm_comf, v * v / (2.0 * max(self.stop_x - self.ego.x, 0.3)))
        self.a_max = self.p.mrm_max
        back = max(8.0, 2.0 * v)
        segs = [(self.ego.x, self.ego.x + back, self.ego.y, self.lane_y)]
        pts = []
        x = self.ego.x - 2.0
        while x < self.road_end + 60.0:
            pts.append((x, shift_profile(x, segs, self.ego.y)))
            x += 1.0
        self.path = Path(pts, "MRM")
        self.req_t = None
        self.next_req_t = self.t + self.p.resume_period
        self._send({"type": L.MRM_NOTICE, "reason": reason, "stop_x": round(self.stop_x, 2), "ego": self.ego.as_dict()})
        self._set("MRM", reason)

    def _logic(self):
        p = self.p
        d = self.dist_to_zone()
        alive = self.infra_alive()
        st = self.state
        if self.req_t is not None and self.t - self.req_t > p.response_timeout:
            self.req_t = None
            self.retries += 1
            if st == "MRC":
                self.next_req_t = self.t + p.resume_period
            elif self.retries >= p.max_retries:
                self._mrm("NO_RESPONSE")
                return
            else:
                self._ev("no response - retry %d/%d" % (self.retries, p.max_retries - 1))
                self._request("RETRY")
                return
        if st == "CRUISE":
            if d is not None and d < p.aware_dist:
                self._set("HAZARD_AWARE", "zone ahead %.0f m" % d)
        elif st == "HAZARD_AWARE":
            self.stop_x = self._default_hold()
            if not alive:
                self._mrm("INFRA_LOST")
            elif d is not None and d < p.request_dist:
                self.retries = 0
                self._request("CONSTRUCTION_AHEAD")
        elif st == "REQUESTING":
            if self.stop_x is None:
                self.stop_x = self._default_hold()
        elif st == "HOLD":
            if not alive:
                self._mrm("INFRA_LOST")
            elif self.retries >= p.max_retries:
                self._mrm("PATH_INVALID")
            elif self.req_t is None and self.t >= self.next_req_t:
                self._request("RETRY_AFTER_WAIT")
        elif st in ("AVOIDING", "RETURNING"):
            hit = self.target_zone()
            if st == "AVOIDING" and not alive and self.ego.x < self.commit_x:
                self._mrm("INFRA_LOST")
                return
            if hit and st == "AVOIDING" and self.ego.x - self.dims.length / 2.0 > hit[1]:
                self._set("RETURNING")
            if st == "RETURNING" and self.ego.x > self.return_end_x + 3.0 and abs(self.ego.y - self.lane_y) < 0.2:
                if hit:
                    self.passed.add(hit[2]["id"])
                self.completed += 1
                self._send({"type": L.AVOID_DONE, "path_id": self.path_id, "result": "COMPLETED"})
                self.path = lane_path(self.ego.x - 5.0, self.road_end + 60.0, self.lane_y)
                self.stop_x = None
                self._set("CRUISE", "zone cleared")
        elif st == "MRM":
            if self.ego.v < 0.05:
                self.ego.v = 0.0
                self._set("MRC", "stopped at x=%.1f" % self.ego.x)
        elif st == "MRC":
            self.stop_x = self.ego.x
            if alive and self.req_t is None and self.t >= self.next_req_t:
                self.a_comf, self.a_max = 1.5, 3.0
                self.retries = 0
                self._request("RESUME_FROM_MRC")
            elif not alive and self.t >= self.next_req_t:
                self.next_req_t = self.t + 5.0
                self._ev("infra link lost - holding MRC, awaiting remote support")

    def _target_v(self):
        st = self.state
        if st == "CRUISE":
            return self.cruise_v
        if st == "MRC":
            return 0.0
        if st in ("AVOIDING", "RETURNING"):
            idx, _ = self.path.nearest(self.ego.x, self.ego.y)
            pt = self.path.pts[idx]
            return pt[2] if len(pt) > 2 else self.p.approach_v
        return self.p.approach_v

    def tick(self, t, dt):
        self.t = t
        self._logic()
        steer = pure_pursuit(self.ego, self.path, self.dims)
        stop = self.stop_x if self.state in ("HAZARD_AWARE", "REQUESTING", "HOLD", "MRM", "MRC") else None
        accel, stopped = speed_command(self.ego, self._target_v(), stop, self.a_comf, self.a_max)
        if stopped:
            self.ego.v = 0.0
            accel = 0.0
        step_bicycle(self.ego, steer, accel, dt, self.dims)
        if self.state not in ("MRM", "MRC"):
            self.a_comf, self.a_max = 1.5, 3.0
        if t - self.last_status_t >= self.p.status_period - 1e-6:
            self.last_status_t = t
            self._send({"type": L.VEH_STATUS, "ego": self.ego.as_dict(), "state": self.state, "path_id": self.path_id})
        self.trace.append((t, self.ego.x, self.ego.y))
