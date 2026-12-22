import math
from dataclasses import dataclass


@dataclass(frozen=True)
class VehicleDims:
    length: float = 4.6
    width: float = 1.9
    wheelbase: float = 2.7
    max_steer: float = 0.6

    @property
    def circle_radius(self):
        return math.hypot(self.length / 6.0, self.width / 2.0)

    @property
    def circle_offsets(self):
        return (-self.length / 3.0, 0.0, self.length / 3.0)


EGO_DIMS = VehicleDims()


def smoothstep5(u):
    if u <= 0.0:
        return 0.0
    if u >= 1.0:
        return 1.0
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)


def shift_profile(x, segments, y_init):
    y = y_init
    for x0, x1, y0, y1 in segments:
        if x < x0:
            return y
        if x <= x1:
            return y0 + (y1 - y0) * smoothstep5((x - x0) / max(x1 - x0, 1e-6))
        y = y1
    return y


def point_in_polygon(px, py, poly):
    inside = False
    count = len(poly)
    for idx in range(count):
        x1, y1 = poly[idx]
        x2, y2 = poly[(idx + 1) % count]
        if (y1 > py) != (y2 > py):
            xc = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
            if px < xc:
                inside = not inside
    return inside


def dist_point_segment(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    den = dx * dx + dy * dy
    u = 0.0 if den < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / den))
    return math.hypot(px - (ax + u * dx), py - (ay + u * dy))


def signed_dist_polygon(px, py, poly):
    count = len(poly)
    best = min(dist_point_segment(px, py, *poly[idx], *poly[(idx + 1) % count]) for idx in range(count))
    return -best if point_in_polygon(px, py, poly) else best


def footprint_circles(x, y, yaw, dims=EGO_DIMS):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + off * c, y + off * s) for off in dims.circle_offsets]


def footprint_clearance(x, y, yaw, poly, dims=EGO_DIMS):
    r = dims.circle_radius
    return min(signed_dist_polygon(cx, cy, poly) - r for cx, cy in footprint_circles(x, y, yaw, dims))


def footprint_point_clearance(x, y, yaw, px, py, dims=EGO_DIMS):
    r = dims.circle_radius
    return min(math.hypot(cx - px, cy - py) - r for cx, cy in footprint_circles(x, y, yaw, dims))


def rect_corners(x, y, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = length / 2.0, width / 2.0
    pts = []
    for lx, ly in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)):
        pts.append((x + lx * c - ly * s, y + lx * s + ly * c))
    return pts


def polygon_x_range(poly):
    xs = [p[0] for p in poly]
    return min(xs), max(xs)


def curvature_series(pts):
    out = [0.0] * len(pts)
    for idx in range(1, len(pts) - 1):
        (x0, y0), (x1, y1), (x2, y2) = pts[idx - 1][:2], pts[idx][:2], pts[idx + 1][:2]
        a = math.hypot(x1 - x0, y1 - y0)
        b = math.hypot(x2 - x1, y2 - y1)
        c = math.hypot(x2 - x0, y2 - y0)
        area2 = abs((x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0))
        den = a * b * c
        out[idx] = 0.0 if den < 1e-9 else 2.0 * area2 / den
    return out


def headings(pts):
    out = []
    for idx in range(len(pts)):
        j0, j1 = max(0, idx - 1), min(len(pts) - 1, idx + 1)
        out.append(math.atan2(pts[j1][1] - pts[j0][1], pts[j1][0] - pts[j0][0]) if j1 > j0 else 0.0)
    return out


class Path:
    def __init__(self, pts, kind="LANE", path_id=0):
        self.pts = [tuple(p) for p in pts]
        self.kind = kind
        self.path_id = path_id
        self.s = [0.0]
        for idx in range(1, len(self.pts)):
            self.s.append(self.s[-1] + math.hypot(self.pts[idx][0] - self.pts[idx - 1][0],
                                                  self.pts[idx][1] - self.pts[idx - 1][1]))
        self._hint = 0

    def nearest(self, x, y):
        best, best_idx = float("inf"), self._hint
        lo = max(0, self._hint - 20)
        hi = min(len(self.pts), self._hint + 200)
        for idx in range(lo, hi):
            d = (self.pts[idx][0] - x) ** 2 + (self.pts[idx][1] - y) ** 2
            if d < best:
                best, best_idx = d, idx
        self._hint = best_idx
        return best_idx, math.sqrt(best)

    def point_at_s(self, s):
        if s <= 0:
            return self.pts[0]
        if s >= self.s[-1]:
            return self.pts[-1]
        lo, hi = 0, len(self.s) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if self.s[mid] <= s:
                lo = mid
            else:
                hi = mid
        u = (s - self.s[lo]) / max(self.s[hi] - self.s[lo], 1e-9)
        p0, p1 = self.pts[lo], self.pts[hi]
        return tuple(a + (b - a) * u for a, b in zip(p0, p1))

    def end_x(self):
        return self.pts[-1][0]


def lane_path(x_from, x_to, y=0.0, v=None, step=2.0):
    pts = []
    x = x_from
    while x <= x_to:
        pts.append((x, y) if v is None else (x, y, v))
        x += step
    return Path(pts, "LANE")
