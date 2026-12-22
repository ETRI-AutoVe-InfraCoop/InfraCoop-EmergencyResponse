import math
from dataclasses import dataclass

from ..geometry import EGO_DIMS


@dataclass
class EgoState:
    x: float
    y: float
    yaw: float
    v: float
    steer: float = 0.0
    accel: float = 0.0

    def as_dict(self):
        return {"x": round(self.x, 3), "y": round(self.y, 3), "yaw": round(self.yaw, 4), "v": round(self.v, 3)}


def step_bicycle(st, steer, accel, dt, dims=EGO_DIMS):
    steer = max(-dims.max_steer, min(dims.max_steer, steer))
    beta = math.atan(0.5 * math.tan(steer))
    st.x += st.v * math.cos(st.yaw + beta) * dt
    st.y += st.v * math.sin(st.yaw + beta) * dt
    st.yaw += st.v / (dims.wheelbase / 2.0) * math.sin(beta) * dt
    st.v = max(0.0, st.v + accel * dt)
    st.steer, st.accel = steer, accel


def pure_pursuit(st, path, dims=EGO_DIMS):
    rx = st.x - 0.5 * dims.wheelbase * math.cos(st.yaw)
    ry = st.y - 0.5 * dims.wheelbase * math.sin(st.yaw)
    idx, _ = path.nearest(st.x, st.y)
    ld = max(4.0, min(12.0, 3.0 + 0.7 * st.v))
    tx, ty = path.point_at_s(path.s[idx] + ld)[:2]
    alpha = math.atan2(ty - ry, tx - rx) - st.yaw
    dist = math.hypot(tx - rx, ty - ry)
    return math.atan2(2.0 * dims.wheelbase * math.sin(alpha), max(dist, 1e-3))


def speed_command(st, v_target, stop_x=None, a_comf=1.5, a_max=3.0, a_acc=1.0, gain=2.0):
    if stop_x is not None:
        d = stop_x - st.x
        v_target = min(v_target, math.sqrt(2.0 * a_comf * max(d, 0.0)))
        if d < 0.3 and st.v < 0.4:
            return -a_max, True
        need = st.v * st.v / (2.0 * max(d, 0.05))
        if need > a_comf:
            return -min(a_max, need * 1.05), False
    return max(-a_max, min(a_acc, gain * (v_target - st.v))), False
