import math

from .. import link as L
from ..scenario import World
from .planner import AvoidancePlanner, decimate

STATE_TEXT = {
    "IDLE": "Idle",
    "MONITORING": "Monitoring",
    "PATH_ASSIGNED": "Path Assigned",
    "WAIT_ISSUED": "Hold Issued",
    "REJECTED": "Rejected",
    "VEH_REJECTED": "Rejected by Vehicle",
    "CANCELLED": "Path Cancelled",
    "SUPPORT": "MRM Support",
    "DONE": "Passage Confirmed",
}


class InfraEdge:
    def __init__(self, sc, link, params=None, events=None, notice_period=1.0, replan_period=1.0):
        self.sc = sc
        self.link = link
        self.world = World(sc)
        self.planner = AvoidancePlanner(sc["road"], params)
        self.events = events or (lambda t, who, text: None)
        self.notice_period = notice_period
        self.replan_period = replan_period
        self.last_replan_t = -math.inf
        self.state = "IDLE"
        self.vehicle_addr = None
        self.ego = None
        self.t = 0.0
        self.last_notice_t = -math.inf
        self.path_id = 0
        self.active = None
        self.candidates = []
        self.last_response = None
        self.request_inputs = None
        self.alerts = []

    def _set(self, state, text=None):
        if state != self.state:
            self.state = state
            self.events(self.t, "INFRA", text or STATE_TEXT[state])

    def poll(self, timeout=0.0):
        for msg, addr in self.link.recv(timeout):
            self.handle(msg, addr)

    def handle(self, msg, addr):
        self.vehicle_addr = addr
        self.t = msg.get("t", self.t)
        kind = msg.get("type")
        if kind == L.VEH_STATUS:
            self._on_status(msg)
        elif kind == L.AVOID_REQUEST:
            self._on_request(msg)
        elif kind == L.AVOID_ACK:
            self._on_ack(msg)
        elif kind == L.AVOID_DONE:
            self._on_done(msg)
        elif kind == L.MRM_NOTICE:
            self._on_mrm(msg)

    def _send(self, msg):
        if self.vehicle_addr is not None:
            self.link.send(dict(msg, t=self.t), self.vehicle_addr)

    def _in_range(self, ego):
        rsu = self.sc["rsu"]
        return math.hypot(ego["x"] - rsu["x"], ego["y"] - rsu["y"]) <= rsu["comm_range"]

    def _on_status(self, msg):
        self.ego = msg["ego"]
        self.world.update(self.t, self.ego["x"])
        if not self._in_range(self.ego):
            return
        if self.state == "IDLE":
            self._set("MONITORING")
        if self.t - self.last_notice_t >= self.notice_period - 1e-6:
            self.last_notice_t = self.t
            self._send(self._notice())
        self._monitor()
        self._replan()

    def _notice(self):
        objs = [{"id": o["id"], "kind": o["kind"], "x": round(o["x"], 2), "y": round(o["y"], 2),
                 "vx": round(o["vx"], 2)} for o in self.world.sensed(self.t)]
        return {"type": L.HAZARD_NOTICE, "rsu": {"x": self.sc["rsu"]["x"], "y": self.sc["rsu"]["y"]},
                "zones": self.sc["zones"], "objects": objs, "alerts": self.alerts,
                "advice": "REQUEST_AVOIDANCE"}

    def _monitor(self):
        a = self.active
        if a is None or not a["accepted"] or self.ego["x"] >= a["commit_x"]:
            return
        fails, blockers = self.planner.recheck(a["points"], self.ego, self.sc["zones"], self.world.sensed(self.t), self.t)
        if fails:
            reason = "+".join(sorted(fails))
            self._send({"type": L.AVOID_CANCEL, "path_id": a["path_id"], "reason": reason, "blockers": sorted(blockers)})
            self.active = None
            self._set("CANCELLED", "path cancelled (%s, obj %s)" % (reason, ",".join(map(str, sorted(blockers))) or "-"))

    def _replan(self):
        a = self.active
        if a is None or not a["accepted"] or self.t - self.last_replan_t < self.replan_period - 1e-6:
            return
        hit = self.planner.target_zone(self.ego, self.sc["zones"])
        if hit is None or self.ego["x"] - self.planner.dims.length / 2.0 > hit[1]:
            return
        if abs(self.ego.get("yaw", 0.0)) > 0.03 or self._shifting(a["points"]):
            return
        self.last_replan_t = self.t
        sensed = self.world.sensed(self.t)
        resp, cands = self.planner.plan(self.ego, self.sc["zones"], sensed, self.t)
        if resp["status"] != "PATH":
            return
        a["rev"] += 1
        a["points"] = resp["points"]
        self.candidates = cands
        out = dict(resp, type=L.AVOID_UPDATE, path_id=a["path_id"], rev=a["rev"], commit_x=a["commit_x"],
                   candidates=self._pack(cands))
        self.last_response = dict(out, status="PATH")
        self._send(out)

    def _shifting(self, pts):
        x0 = self.ego["x"] - 2.0
        x1 = self.ego["x"] + max(1.0, self.ego["v"] * 0.8) + 4.0
        seg = [pt for pt in pts if x0 <= pt[0] <= x1]
        return any(abs(q[1] - p[1]) > 0.01 for p, q in zip(seg, seg[1:]))

    def _on_request(self, msg):
        ego = msg["ego"]
        self.ego = ego
        self.world.update(self.t, ego["x"])
        sensed = self.world.sensed(self.t)
        self.request_inputs = (dict(ego), self.sc["zones"], sensed, self.t)
        resp, cands = self.planner.plan(ego, self.sc["zones"], sensed, self.t)
        self.candidates = cands
        out = dict(resp, type=L.AVOID_RESPONSE, req_id=msg["req_id"], candidates=self._pack(cands))
        if resp["status"] == "PATH":
            self.path_id += 1
            out["path_id"] = self.path_id
            self.active = {"path_id": self.path_id, "points": resp["points"], "commit_x": resp["commit_x"],
                           "accepted": False, "rev": 0}
            self.last_replan_t = self.t
            off = resp.get("disabled") or []
            self.state = ""
            self._set("PATH_ASSIGNED", "path generated (%d/%d feasible, offset %.2f m%s)"
                      % (resp["n_feasible"], resp["n_candidates"], resp["max_offset"],
                         ", features off: " + ",".join(off) if off else ""))
        elif resp["status"] == "WAIT":
            self.state = ""
            self._set("WAIT_ISSUED", "hold issued (%s, obj %s)" % (resp["reason"], ",".join(map(str, resp["blockers"]))))
        else:
            self.state = ""
            self._set("REJECTED", "avoidance rejected (%s)" % resp["reason"])
        self.last_response = out
        self._send(out)

    def _pack(self, cands, limit=12):
        ok = sorted((c for c in cands if c.ok), key=lambda c: c.cost)[:limit]
        bad = [c for c in cands if not c.ok]
        if len(bad) > limit:
            bad = bad[:: max(1, len(bad) // limit)][:limit]
        return [{"offset": c.offset, "length": c.length, "ok": c.ok, "fail": "+".join(sorted(c.fails)),
                 "cost": None if not c.ok else round(c.cost, 3),
                 "pts": [[round(p[0], 1), round(p[1], 2)] for p in decimate(c.pts, 4)]} for c in ok + bad]

    def _on_ack(self, msg):
        if self.active and self.active["path_id"] == msg["path_id"]:
            if msg["result"] == "ACCEPTED":
                self.active["accepted"] = True
                self.alerts = []
                self.events(self.t, "INFRA", "vehicle accepted path %d" % msg["path_id"])
            else:
                self.active = None
                self.state = ""
                self._set("VEH_REJECTED", "vehicle rejected path (%s)" % msg.get("reason", ""))

    def _on_done(self, msg):
        self.active = None
        self.alerts = []
        self._set("DONE", "zone passage confirmed (path %d)" % msg["path_id"])

    def _on_mrm(self, msg):
        self.active = None
        self.alerts = [{"kind": "STOPPED_VEHICLE", "x": msg["stop_x"], "y": msg["ego"]["y"], "reason": msg["reason"]}]
        self.state = ""
        self._set("SUPPORT", "vehicle MRM received (%s) - broadcasting stopped-vehicle alert" % msg["reason"])


def run_forever(edge):
    try:
        while True:
            edge.poll(0.2)
    except KeyboardInterrupt:
        pass
