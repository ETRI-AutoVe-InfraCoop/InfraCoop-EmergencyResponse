import math
import sys
import time
import tkinter as tk
import tkinter.font as tkfont

from . import __version__
from . import scenario as SC
from .geometry import EGO_DIMS, point_in_polygon, rect_corners
from .infra.edge import STATE_TEXT as INFRA_TEXT
from .infra.planner import FEATURES, AvoidancePlanner, PlannerParams, all_features
from .scenario import lane_edges
from .sim import DT, LIMITS, Simulation
from .vehicle.agent import STATE_TEXT as VEH_TEXT

C = {
    "bg": "#0b1120", "card": "#111a2c", "line": "#1f2b44", "text": "#e2e8f0", "muted": "#8b98b0",
    "dim": "#56627a", "accent": "#22d3ee", "accent_dim": "#0b3b47", "ground": "#0d1526",
    "road": "#1b2436", "shoulder": "#151d2e", "lane": "#9aa7bd", "center": "#d4a72c",
    "amber": "#f5a524", "rose": "#fb7185", "green": "#34d399", "violet": "#a78bfa", "blue": "#60a5fa",
    "offroad": "#14120f", "curb": "#4b5567", "ref": "#cbd5e1",
}
SAFETY_ROWS = [("zone gap", "min_zone_clearance"), ("cone gap", "min_cone_gap"), ("worker gap", "min_worker_gap"),
               ("oncoming gap", "min_oncoming_gap"), ("road edge", "min_edge_margin"), ("lat. accel", "peak_lat_acc")]
STATE_COLOR = {
    "CRUISE": "#60a5fa", "HAZARD_AWARE": "#f5a524", "REQUESTING": "#a78bfa", "HOLD": "#fbbf24",
    "AVOIDING": "#22d3ee", "RETURNING": "#34d399", "MRM": "#fb7185", "MRC": "#f43f5e",
}
INFRA_COLOR = {
    "IDLE": "#8b98b0", "MONITORING": "#60a5fa", "PATH_ASSIGNED": "#22d3ee", "WAIT_ISSUED": "#fbbf24",
    "REJECTED": "#fb7185", "VEH_REJECTED": "#fb7185", "CANCELLED": "#fb7185", "SUPPORT": "#f43f5e", "DONE": "#34d399",
}
LOG_COLOR = {"V→I": "#7dd3fc", "I→V": "#fdba74", "VEH": "#a7f3d0", "INFRA": "#c4b5fd", "LOST": "#fb7185"}
STATUS_TEXT = {
    "HAZARD_AWARE": "Work zone notified by RSU - slowing down",
    "REQUESTING": "Avoidance path requested from RSU",
    "HOLD": "RSU HOLD - waiting for a safe gap",
    "AVOIDING": "Following infra-generated avoidance path",
    "RETURNING": "Returning to ego lane",
    "MRC": "Minimal risk condition - stopped in lane",
}


def mix(hex_a, hex_b, u):
    a = [int(hex_a[k:k + 2], 16) for k in (1, 3, 5)]
    b = [int(hex_b[k:k + 2], 16) for k in (1, 3, 5)]
    return "#%02x%02x%02x" % tuple(int(x + (y - x) * u) for x, y in zip(a, b))


def pick(root, names, fallback):
    fams = set(tkfont.families(root))
    return next((n for n in names if n in fams), fallback)


class FlatButton(tk.Label):
    def __init__(self, parent, text, command, ui, width=None):
        super().__init__(parent, text=text, bg=C["card"], fg=C["text"], font=ui.f_ui, padx=ui.px(12), pady=ui.px(4),
                         highlightthickness=1, highlightbackground=C["line"], cursor="hand2")
        if width:
            self.configure(width=width)
        self.command = command
        self.selected = False
        self.bind("<Button-1>", lambda e: self.command())
        self.bind("<Enter>", lambda e: self._paint(True))
        self.bind("<Leave>", lambda e: self._paint(False))

    def select(self, on):
        self.selected = on
        self._paint(False)

    def _paint(self, hover):
        if self.selected:
            self.configure(bg=C["accent_dim"], fg=C["accent"], highlightbackground=C["accent"])
        else:
            self.configure(bg=mix(C["card"], C["line"], 0.8) if hover else C["card"], fg=C["text"],
                           highlightbackground=C["line"])


class FeatureChip(FlatButton):
    def __init__(self, parent, key, ui):
        super().__init__(parent, "", lambda: ui.toggle_feature(key), ui)
        self.key, self.label, self.on, self.enabled = key, FEATURES[key], True, True
        self.set(True)

    def set(self, on, enabled=True):
        self.on, self.enabled = on, enabled
        self.configure(text=("☑  " if on else "☐  ") + self.label, cursor="hand2" if enabled else "arrow")
        self._paint(False)

    def _paint(self, hover):
        if not self.enabled:
            self.configure(bg=C["card"], fg=C["dim"], highlightbackground=C["line"])
        elif self.on:
            self.configure(bg=mix(C["accent_dim"], C["card"], 0.2 if not hover else 0.0), fg=C["accent"],
                           highlightbackground=mix(C["card"], C["accent"], 0.7))
        else:
            self.configure(bg=mix(C["card"], C["rose"], 0.16 if hover else 0.1), fg=C["rose"],
                           highlightbackground=mix(C["card"], C["rose"], 0.6))


class Card(tk.Frame):
    def __init__(self, parent, ui, title, subtitle, rows):
        super().__init__(parent, bg=C["card"], highlightthickness=1, highlightbackground=C["line"])
        head = tk.Frame(self, bg=C["card"])
        head.pack(fill="x", padx=ui.px(12), pady=(ui.px(9), 0))
        tk.Label(head, text=title, bg=C["card"], fg=C["accent"], font=ui.f_head).pack(side="left")
        tk.Label(head, text=subtitle, bg=C["card"], fg=C["dim"], font=ui.f_small).pack(side="left", padx=ui.px(8))
        self.badge = tk.Label(self, text="-", bg=C["card"], font=ui.f_state, padx=ui.px(10), pady=ui.px(2),
                              highlightthickness=1)
        self.badge.pack(anchor="w", padx=ui.px(12), pady=(ui.px(7), ui.px(5)))
        grid = tk.Frame(self, bg=C["card"])
        grid.pack(fill="x", padx=ui.px(12), pady=(0, ui.px(10)))
        self.values = {}
        for idx, key in enumerate(rows):
            tk.Label(grid, text=key, bg=C["card"], fg=C["muted"], font=ui.f_small, anchor="w").grid(
                row=idx, column=0, sticky="w", pady=1)
            val = tk.Label(grid, text="-", bg=C["card"], fg=C["text"], font=ui.f_mono, anchor="w")
            val.grid(row=idx, column=1, sticky="w", padx=(ui.px(12), 0), pady=1)
            self.values[key] = val

    def set_state(self, text, color):
        self.badge.configure(text=text, fg=color, bg=mix(C["card"], color, 0.12),
                             highlightbackground=mix(C["card"], color, 0.55))

    def set(self, key, text, color=None):
        lab = self.values[key]
        if lab.cget("text") != text:
            lab.configure(text=text)
        col = color or C["text"]
        if lab.cget("fg") != col:
            lab.configure(fg=col)


class App:
    def __init__(self, root, scenario_key="S1", infra_addr=None, speed=2):
        self.root = root
        self.infra_addr = infra_addr
        self.f = max(1.0, root.winfo_fpixels("1i") / 96.0)
        sans = pick(root, ("Segoe UI", "Inter", "Helvetica Neue", "DejaVu Sans"), "TkDefaultFont")
        semi = pick(root, ("Segoe UI Semibold", "Segoe UI", "DejaVu Sans"), sans)
        mono = pick(root, ("Cascadia Mono", "Consolas", "JetBrains Mono", "DejaVu Sans Mono"), "TkFixedFont")
        self.f_ui = (sans, 10)
        self.f_small = (sans, 9)
        self.f_tiny = (sans, 8)
        self.f_head = (semi, 9, "bold")
        self.f_state = (semi, 11)
        self.f_title = (semi, 13)
        self.f_mono = (mono, 9)
        self.f_mono_s = (mono, 8)
        root.title("InfraCoop Emergency Response  v%s" % __version__)
        root.configure(bg=C["bg"])
        self.keys = list(SC.SCENARIOS)
        self.key = scenario_key if scenario_key in self.keys else self.keys[0]
        self.speed = speed
        self.show_cand = True
        self.features = all_features()
        self.ref = None
        self.ref_src = None
        self.running = False
        self.sim = None
        self.acc = 0.0
        self.last_wall = time.perf_counter()
        self.scale = 11.0 * self.f
        self._build()
        self.reset()
        self._loop()

    def px(self, v):
        return int(round(v * self.f))

    def _build(self):
        r = self.root
        top = tk.Frame(r, bg=C["bg"])
        top.grid(row=0, column=0, columnspan=2, sticky="ew", padx=self.px(14), pady=(self.px(12), self.px(6)))
        brand = tk.Frame(top, bg=C["bg"])
        brand.pack(side="left")
        tk.Label(brand, text="INFRACOOP", bg=C["bg"], fg=C["accent"], font=self.f_head).pack(anchor="w")
        tk.Label(brand, text="Infrastructure-Cooperative Emergency Response", bg=C["bg"], fg=C["text"],
                 font=self.f_title).pack(anchor="w")
        ctl = tk.Frame(top, bg=C["bg"])
        ctl.pack(side="right")
        self.btn_run = FlatButton(ctl, "▶  Run", self.toggle, self, width=9)
        self.btn_run.pack(side="left", padx=2)
        FlatButton(ctl, "↺  Reset", self.reset, self, width=9).pack(side="left", padx=(2, self.px(14)))
        tk.Label(ctl, text="SPEED", bg=C["bg"], fg=C["dim"], font=self.f_head).pack(side="left", padx=(0, 6))
        self.speed_btns = {}
        for val in (1, 2, 4, 8):
            b = FlatButton(ctl, "%d×" % val, lambda v=val: self._set_speed(v), self)
            b.pack(side="left", padx=1)
            self.speed_btns[val] = b
        self.cand_btn = FlatButton(ctl, "Candidates", self._toggle_cand, self)
        self.cand_btn.pack(side="left", padx=(self.px(14), 0))

        tabs = tk.Frame(r, bg=C["bg"])
        tabs.grid(row=1, column=0, columnspan=2, sticky="ew", padx=self.px(14), pady=(0, self.px(8)))
        tk.Label(tabs, text="SCENARIO", bg=C["bg"], fg=C["dim"], font=self.f_head).pack(side="left", padx=(0, 8))
        self.tab_btns = {}
        for k in self.keys:
            b = FlatButton(tabs, "%s  %s" % (k, SC.SCENARIOS[k]["name"]), lambda kk=k: self._set_key(kk), self)
            b.pack(side="left", padx=(0, 4))
            self.tab_btns[k] = b
        self.mode = tk.Label(tabs, text="", bg=C["bg"], fg=C["dim"], font=self.f_small)
        self.mode.pack(side="right")

        feats = tk.Frame(r, bg=C["bg"])
        feats.grid(row=2, column=0, columnspan=2, sticky="ew", padx=self.px(14), pady=(0, self.px(8)))
        tk.Label(feats, text="RSU PLANNER", bg=C["bg"], fg=C["dim"], font=self.f_head).pack(side="left", padx=(0, 8))
        self.feat_chips = {}
        for k in FEATURES:
            chip = FeatureChip(feats, k, self)
            chip.pack(side="left", padx=(0, 4))
            if self.infra_addr is not None:
                chip.set(True, enabled=False)
            self.feat_chips[k] = chip
        hint = ("toggle a feature to re-run and compare with the reference path" if self.infra_addr is None
                else "features are set on the RSU server (--disable)")
        tk.Label(feats, text=hint, bg=C["bg"], fg=C["dim"], font=self.f_small).pack(side="right")

        left = tk.Frame(r, bg=C["bg"])
        left.grid(row=3, column=0, sticky="nsew", padx=(self.px(14), self.px(6)), pady=(0, self.px(14)))
        self.cw = self.px(880)
        self.ov = tk.Canvas(left, width=self.cw, height=self.px(74), bg=C["card"], highlightthickness=1,
                            highlightbackground=C["line"])
        self.ov.pack(fill="x")
        self.cv = tk.Canvas(left, width=self.cw, height=self.px(270), bg=C["ground"], highlightthickness=1,
                            highlightbackground=C["line"])
        self.cv.pack(fill="both", expand=True, pady=(self.px(6), 0))
        self.sq = tk.Canvas(left, width=self.cw, height=self.px(150), bg=C["card"], highlightthickness=1,
                            highlightbackground=C["line"])
        self.sq.pack(fill="x", pady=(self.px(6), 0))
        self.tl = tk.Canvas(left, width=self.cw, height=self.px(64), bg=C["card"], highlightthickness=1,
                            highlightbackground=C["line"])
        self.tl.pack(fill="x", pady=(self.px(6), 0))
        self.desc = tk.Label(left, text="", bg=C["bg"], fg=C["muted"], font=self.f_small, justify="left",
                             anchor="w", wraplength=self.cw)
        self.desc.pack(fill="x", pady=(self.px(8), 0))

        right = tk.Frame(r, bg=C["bg"])
        right.grid(row=3, column=1, sticky="nsew", padx=(self.px(6), self.px(14)), pady=(0, self.px(14)))
        self.vcard = Card(right, self, "VEHICLE", "OBU · on-board planner",
                          ["speed", "position", "zone ahead", "request", "MRM"])
        self.vcard.pack(fill="x")
        self.icard = Card(right, self, "INFRASTRUCTURE", "RSU · edge server",
                          ["perceived", "response", "candidates", "path", "alert", "V2I link"])
        self.icard.pack(fill="x", pady=(self.px(8), 0))
        self.scard = Card(right, self, "SAFETY MONITOR", "ground truth · simulator",
                          [name for name, _ in SAFETY_ROWS] + ["reference"])
        self.scard.pack(fill="x", pady=(self.px(8), 0))
        lf = tk.Frame(right, bg=C["card"], highlightthickness=1, highlightbackground=C["line"])
        lf.pack(fill="both", expand=True, pady=(self.px(8), 0))
        tk.Label(lf, text="EVENT LOG", bg=C["card"], fg=C["accent"], font=self.f_head).pack(
            anchor="w", padx=self.px(12), pady=(self.px(9), self.px(4)))
        self.log = tk.Text(lf, width=62, height=7, font=self.f_mono_s, bg=C["card"], fg=C["text"], relief="flat",
                           wrap="none", highlightthickness=0, insertbackground=C["text"], padx=self.px(10))
        self.log.pack(fill="both", expand=True, pady=(0, self.px(8)))
        for tag, col in LOG_COLOR.items():
            self.log.tag_configure(tag, foreground=col)
        self.log.tag_configure("T", foreground=C["dim"])
        r.columnconfigure(0, weight=1)
        r.rowconfigure(3, weight=1)

    def _set_speed(self, v):
        self.speed = v
        for k, b in self.speed_btns.items():
            b.select(k == v)

    def _toggle_cand(self):
        self.show_cand = not self.show_cand
        self.cand_btn.select(self.show_cand)

    def toggle_feature(self, key):
        if self.infra_addr is not None:
            return
        self.features[key] = not self.features[key]
        self.feat_chips[key].set(self.features[key])
        self.reset()
        self.toggle()

    def _set_key(self, k):
        self.key = k
        self.reset()

    def reset(self):
        if self.sim is not None:
            self.sim.close()
        sc = SC.build(self.key)
        self.sim = Simulation(sc, infra_addr=self.infra_addr, planner_params=PlannerParams(features=dict(self.features)))
        self.ref, self.ref_src = None, None
        va, ia = self.sim.veh_link.addr, self.sim.vehicle.infra_addr
        self.mode.configure(text="%s  ·  OBU %s:%d ⇄ RSU %s:%d" % (
            "embedded RSU" if self.infra_addr is None else "remote RSU", va[0], va[1], ia[0], ia[1]))
        self.edges = lane_edges(sc["road"])
        self.junctions = SC.junction_polygons(sc["road"])
        sides = {j["side"] for j in self.junctions}
        self.view_k = 0.7 if 1.0 in sides else (0.4 if sides else 0.58)
        self.running = False
        self.btn_run.configure(text="▶  Run")
        self.log.delete("1.0", "end")
        self.log_shown = 0
        self.desc.configure(text="%s · %s  -  %s" % (sc["key"], sc["name"], sc["desc"]))
        for k, b in self.tab_btns.items():
            b.select(k == self.key)
        self._set_speed(self.speed)
        self.cand_btn.select(self.show_cand)
        self.draw()

    def toggle(self):
        if self.sim.finished:
            self.reset()
        self.running = not self.running
        self.btn_run.configure(text="❚❚  Pause" if self.running else "▶  Resume")
        self.last_wall = time.perf_counter()

    def _loop(self):
        now = time.perf_counter()
        if self.running:
            self.acc += min(now - self.last_wall, 0.1) * self.speed
            while self.acc >= DT:
                self.acc -= DT
                self.sim.step()
                if self.sim.finished:
                    self.running = False
                    self.btn_run.configure(text="▶  Replay")
                    break
        self.last_wall = now
        self.draw()
        self.root.after(33, self._loop)

    def advance_to(self, t):
        while self.sim.t < t and not self.sim.finished:
            self.sim.step()

    def w2s(self, x, y):
        return (x - self.cam_x) * self.scale + self.cw / 2.0, self.ch * self.view_k - (y - 1.75) * self.scale

    def draw(self):
        self.ch = self.cv.winfo_height() if self.cv.winfo_height() > 10 else self.px(270)
        self.scale = 11.0 * self.f * min(1.4, max(1.0, self.ch / (270.0 * self.f)))
        self.cam_x = self.sim.vehicle.ego.x + 0.5 * self.cw / (2.0 * self.scale)
        self._draw_main()
        self._draw_overview()
        self._draw_timeline()
        self._draw_sequence()
        self._draw_cards()
        self._draw_log()

    def _flat(self, pts):
        out = []
        for p in pts:
            out.extend(self.w2s(p[0], p[1]))
        return out

    def _poly(self, pts, **kw):
        return self.cv.create_polygon(*self._flat(pts), **kw)

    def _line(self, pts, **kw):
        flat = self._flat(pts)
        if len(flat) >= 4:
            self.cv.create_line(*flat, **kw)

    def _round_rect(self, cv, x0, y0, x1, y1, r, **kw):
        pts = [x0 + r, y0, x1 - r, y0, x1, y0, x1, y0 + r, x1, y1 - r, x1, y1, x1 - r, y1, x0 + r, y1, x0, y1,
               x0, y1 - r, x0, y0 + r, x0, y0]
        return cv.create_polygon(*pts, smooth=True, **kw)

    def _chip(self, cv, x, y, text, color, anchor="center", font=None):
        tid = cv.create_text(x, y, text=text, fill=color, font=font or self.f_small, anchor=anchor)
        x0, y0, x1, y1 = cv.bbox(tid)
        rid = self._round_rect(cv, x0 - self.px(8), y0 - self.px(3), x1 + self.px(8), y1 + self.px(3), self.px(8),
                               fill=mix(C["card"], color, 0.14), outline=mix(C["card"], color, 0.6))
        cv.tag_raise(tid, rid)

    def _draw_main(self):
        cv, sim, v = self.cv, self.sim, self.sim.vehicle
        cv.delete("all")
        sc = sim.sc
        half = self.cw / (2.0 * self.scale)
        x0, x1 = self.cam_x - half - 5, self.cam_x + half + 5
        re, rl, cl, ll, le = self.edges
        self._poly([(x0, re - 8.0), (x1, re - 8.0), (x1, le + 8.0), (x0, le + 8.0)], fill=C["offroad"], outline="")
        self._poly([(x0, re), (x1, re), (x1, le), (x0, le)], fill=C["shoulder"], outline="")
        drivable = self.features.get("drivable_space", True) and self.infra_addr is None
        for j in self.junctions:
            if j["x1"] < x0 - 5 or j["x0"] > x1 + 5:
                continue
            poly = j["polygon"]
            self._poly(poly, fill=mix(C["road"], C["green"], 0.10) if drivable else C["road"], outline="")
            self._line(poly[1:-1], fill=C["curb"], width=self.px(2))
            if drivable:
                self._line(poly[1:-1], fill=C["green"], width=1, dash=(5, 4))
            half_w, sg, je = j["width"] / 2.0, j["side"], j["edge"]
            self._line([(j["x"], je + sg * 4.0), (j["x"], je + sg * j["depth"])], fill=C["center"], width=1,
                       dash=(8, 6))
            sl = (j["x"] - half_w + 0.3, j["x"]) if sg > 0 else (j["x"], j["x"] + half_w - 0.3)
            self._line([(sl[0], je + sg * 6.0), (sl[1], je + sg * 6.0)], fill=C["lane"], width=self.px(3))
            sx, sy = self.w2s(j["x"] - half_w - 0.8, je + sg * 5.0)
            cv.create_text(sx, sy, text="SIDE ROAD", anchor="e", font=self.f_tiny, fill=C["dim"])
            sx, sy = self.w2s(j["x"] + half_w + 1.0, je + sg * 5.0)
            if drivable:
                cv.create_text(sx, sy, text="INFRA DRIVABLE SPACE  ·  junction mouth", anchor="w", font=self.f_tiny,
                               fill=C["green"])
            else:
                cv.create_text(sx, sy, text="T-JUNCTION  ·  outside map lane corridor", anchor="w", font=self.f_tiny,
                               fill=C["muted"])
        for ey, sg in ((re, -1.0), (le, 1.0)):
            cut = x0
            for j in sorted((j for j in self.junctions if j["side"] == sg), key=lambda j: j["x0"]):
                self._line([(cut, ey), (j["x0"], ey)], fill=C["curb"], width=self.px(2))
                cut = j["x1"]
            self._line([(cut, ey), (x1, ey)], fill=C["curb"], width=self.px(2))
        lx = self.cam_x + half - 14.0
        for y in (re - 3.4, le + 1.2):
            if any(j["x0"] - 2 < lx < j["x1"] + 14 and (y - cl) * j["side"] > 0 for j in self.junctions):
                continue
            _, sy = self.w2s(x0, y)
            cv.create_text(self.cw - self.px(14), sy, text="OFF-ROAD  ·  CURB / DITCH", anchor="e", font=self.f_tiny,
                           fill=mix(C["offroad"], C["muted"], 0.7))
        self._poly([(x0, rl), (x1, rl), (x1, ll), (x0, ll)], fill=C["road"], outline="")
        for y in (rl, ll):
            self._line([(x0, y), (x1, y)], fill=C["lane"], width=1)
        for dy in (-0.09, 0.09):
            self._line([(x0, cl + dy), (x1, cl + dy)], fill=C["center"], width=1)
        tick = math.floor(x0 / 10.0) * 10
        while tick < x1:
            sx, sy = self.w2s(tick, re)
            cv.create_line(sx, sy + self.px(4), sx, sy + self.px(8), fill=C["dim"])
            if tick % 20 == 0:
                cv.create_text(sx, sy + self.px(18), text="%d m" % tick, font=self.f_tiny, fill=C["dim"])
            tick += 10
        _, sy = self.w2s(x0, cl + 1.75)
        cv.create_text(self.px(14), sy, text="◀ ONCOMING", anchor="w", font=self.f_tiny, fill=C["dim"])
        _, sy = self.w2s(x0, 0.0)
        cv.create_text(self.px(14), sy, text="EGO LANE ▶", anchor="w", font=self.f_tiny, fill=C["dim"])

        rs = sc["rsu"]
        rx, ry = self.w2s(rs["x"], rs["y"])
        rr = self.px(150)
        cv.create_arc(rx - rr, ry - rr * 0.55, rx + rr, ry + rr * 0.55, start=200, extent=140, style="arc",
                      outline=mix(C["ground"], C["blue"], 0.35), dash=(3, 4))
        for z in sc["zones"]:
            self._poly(z["polygon"], fill=mix(C["road"], C["amber"], 0.16), outline=mix(C["road"], C["amber"], 0.75),
                       width=1)
            self._hatch(z["polygon"])
            self._cones(z["polygon"])
            zx = sum(p[0] for p in z["polygon"]) / len(z["polygon"])
            sx, sy = self.w2s(zx, -0.55)
            cv.create_text(sx, sy, text="WORK ZONE  ·  LANE CLOSED", font=self.f_head, fill=C["amber"])

        resp = v.response if v.state in ("REQUESTING", "HOLD", "AVOIDING", "MRC") else None
        if resp and self.show_cand:
            for c in resp.get("candidates", []):
                col = mix(C["road"], C["green"], 0.45) if c["ok"] else mix(C["road"], C["rose"], 0.35)
                self._line(c["pts"], fill=col, width=1)
        ref = self._reference()
        if ref is not None and ref.get("status") != "PATH":
            self._chip(cv, self.px(22), self.px(56), "REFERENCE PLANNER (all features) would issue %s (%s)"
                       % ("HOLD" if ref["status"] == "WAIT" else ref["status"], ref.get("reason", "")), C["ref"],
                       anchor="w", font=self.f_small)
        if ref is not None and ref.get("status") == "PATH":
            self._line(ref["points"], fill=C["ref"], width=self.px(2), dash=(7, 5))
            tip = max(ref["points"], key=lambda q: abs(q[1]))
            sx, sy = self.w2s(tip[0], tip[1] + (0.9 if tip[1] >= 0 else -0.9))
            cv.create_text(sx, sy, text="REFERENCE  ·  all features on", font=self.f_tiny, fill=C["ref"])
        if v.last_reject and v.path.kind != "AVOID":
            bad, why = v.last_reject
            self._line([q[:2] for q in bad["points"]], fill=C["rose"], width=self.px(2), dash=(4, 3))
            tip = max(bad["points"], key=lambda q: abs(q[1]))
            sx, sy = self.w2s(tip[0] - 6.0, tip[1] + (0.9 if tip[1] >= 0 else -0.9))
            self._chip(cv, sx, sy, "REJECTED BY VEHICLE · %s" % why, C["rose"], font=self.f_tiny)
        if v.path.kind == "AVOID":
            self._line(v.path.pts, fill=mix(C["road"], C["accent"], 0.3), width=self.px(8), capstyle="round")
            self._line(v.path.pts, fill=C["accent"], width=self.px(2))
        elif v.path.kind == "MRM":
            self._line(v.path.pts[:60], fill=C["violet"], width=self.px(2), dash=(6, 4))
        if v.stop_x is not None and v.state in ("HAZARD_AWARE", "REQUESTING", "HOLD", "MRM", "MRC"):
            fx = v.stop_x + EGO_DIMS.length / 2.0
            self._line([(fx, rl + 0.15), (fx, cl - 0.15)], fill=C["rose"], width=self.px(2))
            sx, sy = self.w2s(fx, rl)
            cv.create_text(sx, sy + self.px(9), text="STOP", font=self.f_tiny, fill=C["rose"])

        sensed = {o["id"] for o in v.infra_objects}
        for o in sim.world.vehicles(sim.t):
            if x0 - 10 < o["x"] < x1 + 10:
                seen = o["id"] in sensed
                self._car(o["x"], o["y"], math.pi, o["length"], o["width"], mix(C["road"], C["blue"], 0.5),
                          C["blue"] if seen else mix(C["road"], C["blue"], 0.7))
                sx, sy = self.w2s(o["x"], o["y"] + 1.6)
                cv.create_text(sx, sy, text="#%d%s" % (o["id"], "  · infra-detected" if seen else ""),
                               font=self.f_tiny, fill=C["blue"])
        cones = sim.world.cones()
        ignored = not self.features.get("drivable_space", True) and self.infra_addr is None
        for c in cones:
            sx, sy = self.w2s(c["x"], c["y"])
            h = self.px(6)
            cv.create_polygon(sx, sy - h, sx - h * 0.85, sy + h * 0.75, sx + h * 0.85, sy + h * 0.75,
                              fill="#fb923c", outline="#fed7aa")
        if cones and x0 - 10 < cones[0]["x"] < x1 + 10:
            top = max(cones, key=lambda c: c["y"])
            sx, sy = self.w2s(top["x"], top["y"] + 0.75)
            cv.create_text(sx, sy, text="UNREGISTERED CONES · infra-perceived" + ("  (ignored)" if ignored else ""),
                           font=self.f_tiny, fill=C["rose"] if ignored else "#fdba74")
        for w in sim.world.workers(sim.t):
            sx, sy = self.w2s(w["x"], w["y"])
            a, b = self.px(5), self.px(12)
            cv.create_oval(sx - b, sy - b, sx + b, sy + b, outline=mix(C["road"], C["amber"], 0.6), dash=(2, 2))
            cv.create_oval(sx - a, sy - a, sx + a, sy + a, fill=C["amber"], outline="")
            cv.create_text(sx, sy - self.px(20), text="WORKER", font=self.f_head, fill=C["amber"])

        e = v.ego
        col = C["rose"] if sim.crash else STATE_COLOR.get(v.state, C["text"])
        self._car(e.x, e.y, e.yaw, EGO_DIMS.length, EGO_DIMS.width, "#e8edf5", col, ego=True)
        sx, sy = self.w2s(e.x, e.y - 1.75)
        cv.create_text(sx, sy, text="EGO", font=self.f_head, fill=C["text"])
        for kind, (vx, vy, _) in sim.violations.items():
            sx, sy = self.w2s(vx, vy)
            rr = self.px(16)
            cv.create_oval(sx - rr, sy - rr, sx + rr, sy + rr, outline=C["rose"], width=self.px(2))
            cv.create_line(sx - rr * 0.5, sy - rr * 0.5, sx + rr * 0.5, sy + rr * 0.5, fill=C["rose"], width=self.px(2))
            cv.create_line(sx - rr * 0.5, sy + rr * 0.5, sx + rr * 0.5, sy - rr * 0.5, fill=C["rose"], width=self.px(2))
            self._chip(cv, sx, sy + rr + self.px(12), LIMITS[kind][0].upper(), C["rose"], font=self.f_tiny)
        self._rsu(rx, ry)
        self._comm(rx, ry, e)
        self._status_chip()
        if sim.crash:
            sx, sy = self.w2s(e.x, e.y)
            for k in range(3):
                rr = self.px(22 + 12 * k)
                cv.create_oval(sx - rr, sy - rr, sx + rr, sy + rr, outline=mix(C["road"], C["rose"], 1.0 - 0.3 * k),
                               width=self.px(2))
            self._chip(cv, self.cw / 2.0, self.px(92), "COLLISION  ·  %s at x %.1f m  ·  t %.1f s  ·  simulation stopped"
                       % (sim.crash["label"], sim.crash["x"], sim.crash["t"]), C["rose"], font=self.f_ui)

    def _reference(self):
        inf = self.sim.infra
        if inf is None or all(self.features.values()) or inf.request_inputs is None:
            return None
        if self.ref_src is not inf.request_inputs:
            self.ref_src = inf.request_inputs
            self.ref = AvoidancePlanner(self.sim.sc["road"]).plan(*inf.request_inputs)[0]
        return self.ref

    def _car(self, x, y, yaw, length, width, fill, outline, ego=False):
        self._poly(rect_corners(x, y, yaw, length, width), fill=fill, outline=outline, width=self.px(2 if ego else 1))
        gx = x + 0.22 * length * math.cos(yaw)
        gy = y + 0.22 * length * math.sin(yaw)
        self._poly(rect_corners(gx, gy, yaw, length * 0.16, width * 0.76), fill=mix(fill, C["bg"], 0.55), outline="")

    def _hatch(self, poly):
        xs = [p[0] for p in poly]
        col = mix(C["road"], C["amber"], 0.3)
        ys = [p[1] for p in poly]
        lo, hi = min(ys) + 0.05, max(ys) - 0.05
        k = min(xs)
        while k < max(xs):
            a, b = (k, lo), (k + (hi - lo) * 0.8, hi)
            if point_in_polygon(*a, poly) and point_in_polygon(*b, poly):
                self._line([a, b], fill=col, width=1)
            k += 2.0

    def _cones(self, poly):
        n = len(poly)
        for idx in range(n):
            (ax, ay), (bx, by) = poly[idx], poly[(idx + 1) % n]
            if ay < -2.0 and by < -2.0:
                continue
            seg = math.hypot(bx - ax, by - ay)
            k = 0.0
            while k <= seg:
                u = k / max(seg, 1e-6)
                sx, sy = self.w2s(ax + (bx - ax) * u, ay + (by - ay) * u)
                h = self.px(4)
                self.cv.create_polygon(sx, sy - h, sx - h * 0.8, sy + h * 0.7, sx + h * 0.8, sy + h * 0.7,
                                       fill=C["amber"], outline="")
                k += 3.5

    def _rsu(self, rx, ry):
        cv, h = self.cv, self.px(26)
        cv.create_line(rx, ry, rx, ry - h, fill=C["muted"], width=self.px(2))
        self._round_rect(cv, rx - self.px(16), ry - h - self.px(15), rx + self.px(16), ry - h + self.px(2),
                         self.px(4), fill=C["card"], outline=C["blue"])
        cv.create_text(rx, ry - h - self.px(6), text="RSU", fill=C["blue"], font=self.f_head)
        for k in (1, 2):
            rr = self.px(14 + 6 * k)
            cv.create_arc(rx - rr, ry - h - self.px(6) - rr, rx + rr, ry - h - self.px(6) + rr, start=55, extent=70,
                          style="arc", outline=mix(C["ground"], C["blue"], 0.6 / k))
        cv.create_text(rx + self.px(24), ry - h - self.px(6), text="edge camera + V2I", anchor="w",
                       font=self.f_tiny, fill=C["muted"])

    def _comm(self, rx, ry, e):
        sim = self.sim
        recent = [m for m in sim.log[-30:] if m["type"] != "EVENT" and sim.t - m["t"] < 0.6]
        if not recent:
            return
        m = recent[-1]
        ex, ey = self.w2s(e.x, e.y)
        sy0 = ry - self.px(42)
        col = C["rose"] if m["lost"] else (C["accent"] if m["who"] == "V→I" else C["amber"])
        self.cv.create_line(rx, sy0, ex, ey - self.px(10), fill=col, width=1, dash=(4, 4),
                            arrow="last" if m["who"] == "I→V" else "first", arrowshape=(8, 10, 3))
        mx, my = (rx + ex) / 2.0, (sy0 + ey) / 2.0 - self.px(10)
        self._chip(self.cv, mx, my, ("%s  %s" % (m["who"], m["type"])) + ("  ✕ LOST" if m["lost"] else ""), col,
                   font=self.f_mono_s)

    def _status_chip(self):
        v = self.sim.vehicle
        if self.sim.crash:
            msg = None
        elif v.state == "MRM":
            msg = "Minimal risk maneuver - %s" % v.mrm_reason
        elif v.state == "CRUISE" and v.completed:
            msg = "Work zone cleared - back in ego lane"
        else:
            msg = STATUS_TEXT.get(v.state)
        if msg:
            col = C["green"] if v.state == "CRUISE" else STATE_COLOR.get(v.state, C["text"])
            self._chip(self.cv, self.px(22), self.px(24), "●  " + msg, col, anchor="w", font=self.f_ui)
        self.cv.create_text(self.cw - self.px(14), self.px(24), anchor="e", font=self.f_mono,
                            text="t = %5.1f s" % self.sim.t, fill=C["muted"])

    def _draw_overview(self):
        ov, sim = self.ov, self.sim
        ov.delete("all")
        L = sim.sc["road"]["length"]
        H = self.px(74)
        pad = self.px(14)
        sx = (self.cw - 2 * pad) / L
        x_of = lambda x: pad + x * sx
        y_of = lambda y: H * 0.64 - (y - 1.75) * self.px(3.2)
        re, rl, cl, ll, le = self.edges
        for j in self.junctions:
            hw = j["width"] / 2.0
            ov.create_rectangle(x_of(j["x"] - hw), y_of(le) if j["side"] > 0 else y_of(re), x_of(j["x"] + hw),
                                self.px(20) if j["side"] > 0 else H, fill=C["road"], outline="")
        ov.create_rectangle(x_of(0), y_of(le), x_of(L), y_of(re), fill=C["road"], outline="")
        ov.create_line(x_of(0), y_of(cl), x_of(L), y_of(cl), fill=C["center"])
        for z in sim.sc["zones"]:
            flat = []
            for x, y in z["polygon"]:
                flat += [x_of(x), y_of(y)]
            ov.create_polygon(*flat, fill=mix(C["road"], C["amber"], 0.6), outline="")
        rs = sim.sc["rsu"]
        yb = y_of(le) - self.px(9)
        st = min(rs["sense_to"], L)
        ov.create_line(x_of(rs["sense_from"]), yb, x_of(st), yb, fill=mix(C["card"], C["blue"], 0.55),
                       width=self.px(2))
        ov.create_text(x_of(st) + self.px(6), yb, text="RSU sensing coverage", anchor="w",
                       font=self.f_tiny, fill=C["muted"])
        ov.create_rectangle(x_of(rs["x"]) - 3, yb - 3, x_of(rs["x"]) + 3, yb + 3, fill=C["blue"], outline="")
        ov.create_text(pad, self.px(12), text="ROUTE OVERVIEW", anchor="w", font=self.f_head, fill=C["accent"])
        ov.create_text(self.cw - pad, self.px(12), text="0 - %d m" % L, anchor="e", font=self.f_tiny, fill=C["dim"])
        for o in sim.world.vehicles(sim.t):
            if 0 <= o["x"] <= L:
                ov.create_oval(x_of(o["x"]) - 3, y_of(o["y"]) - 3, x_of(o["x"]) + 3, y_of(o["y"]) + 3,
                               fill=C["blue"], outline="")
        e = sim.vehicle.ego
        half = self.cw / (2.0 * self.scale)
        ov.create_rectangle(x_of(self.cam_x - half), y_of(le) - 2, x_of(self.cam_x + half), y_of(re) + 2,
                            outline=C["muted"], dash=(2, 3))
        ov.create_oval(x_of(e.x) - 4, y_of(e.y) - 4, x_of(e.x) + 4, y_of(e.y) + 4,
                       fill=STATE_COLOR.get(sim.vehicle.state, C["text"]), outline="")

    def _draw_timeline(self):
        tl, sim = self.tl, self.sim
        tl.delete("all")
        pad = self.px(14)
        dur = sim.sc["duration"]
        x_of = lambda t: pad + t / dur * (self.cw - 2 * pad)
        y0, y1 = self.px(30), self.px(43)
        tl.create_text(pad, self.px(12), text="VEHICLE STATE TIMELINE", anchor="w", font=self.f_head, fill=C["accent"])
        tl.create_rectangle(x_of(0), y0, x_of(dur), y1, fill=C["bg"], outline="")
        seq = sim.timeline + [(sim.t, None)]
        for (ta, st), (tb, _) in zip(seq, seq[1:]):
            col = STATE_COLOR.get(st, C["muted"])
            tl.create_rectangle(x_of(ta), y0, x_of(tb), y1, fill=mix(C["card"], col, 0.7), outline="")
            if x_of(tb) - x_of(ta) > self.px(80):
                tl.create_text((x_of(ta) + x_of(tb)) / 2, (y0 + y1) / 2, text=VEH_TEXT[st], fill=C["bg"],
                               font=self.f_tiny)
        marks = {"AVOID_REQUEST": C["accent"], "AVOID_RESPONSE": C["amber"], "AVOID_CANCEL": C["rose"],
                 "MRM_NOTICE": C["violet"], "AVOID_DONE": C["green"]}
        for m in sim.log:
            col = marks.get(m["type"])
            if col:
                x = x_of(m["t"])
                tl.create_line(x, y0 - self.px(7), x, y0 - 1, fill=C["rose"] if m["lost"] else col, width=self.px(2))
        x = x_of(sim.t)
        tl.create_line(x, y0 - self.px(9), x, y1 + self.px(3), fill=C["text"])
        tick = 0
        while tick <= dur:
            tl.create_text(x_of(tick), y1 + self.px(11), text="%ds" % tick, font=self.f_tiny, fill=C["dim"])
            tick += 10
        lx = self.cw - pad
        for name, col in (("done", C["green"]), ("MRM", C["violet"]), ("cancel", C["rose"]),
                          ("response", C["amber"]), ("request", C["accent"])):
            t_id = tl.create_text(lx, self.px(12), text=name, anchor="e", font=self.f_tiny, fill=C["muted"])
            bx0 = tl.bbox(t_id)[0]
            tl.create_line(bx0 - self.px(6), self.px(7), bx0 - self.px(6), self.px(17), fill=col, width=self.px(2))
            lx = bx0 - self.px(18)

    def _draw_sequence(self):
        sq, sim = self.sq, self.sim
        sq.delete("all")
        w = sq.winfo_width() if sq.winfo_width() > 10 else self.cw
        h = sq.winfo_height() if sq.winfo_height() > 10 else self.px(150)
        pad, lab = self.px(14), self.px(78)
        window = 20.0
        t1 = max(sim.t, window)
        t0 = t1 - window
        x_of = lambda t: pad + lab + (t - t0) / window * (w - 2 * pad - lab - self.px(60))
        ya, yb = self.px(62), h - self.px(42)
        sq.create_text(pad, self.px(14), text="V2I MESSAGE SEQUENCE", anchor="w", font=self.f_head, fill=C["accent"])
        sq.create_text(w - pad, self.px(14), text="last %d s" % window, anchor="e", font=self.f_tiny, fill=C["dim"])
        for y, name, col in ((ya, "RSU", C["blue"]), (yb, "VEHICLE", C["text"])):
            sq.create_line(pad + lab, y, w - pad, y, fill=C["line"], width=self.px(2))
            sq.create_text(pad, y, text=name, anchor="w", font=self.f_head, fill=col)
        tick = math.ceil(t0 / 5.0) * 5
        while tick <= t1:
            x = x_of(tick)
            sq.create_line(x, ya + self.px(4), x, yb - self.px(4), fill=mix(C["card"], C["line"], 0.7), dash=(1, 4))
            sq.create_text(x, (ya + yb) / 2, text="%ds" % tick, font=self.f_tiny, fill=C["dim"])
            tick += 5
        names = {"HAZARD_NOTICE": "NOTICE", "AVOID_REQUEST": "REQUEST", "AVOID_ACK": "ACK", "AVOID_UPDATE": "UPDATE",
                 "AVOID_CANCEL": "CANCEL", "AVOID_DONE": "DONE", "MRM_NOTICE": "MRM"}
        colors = {"REQUEST": C["accent"], "ACK": C["accent"], "DONE": C["green"], "MRM": C["violet"],
                  "CANCEL": C["rose"], "NOTICE": C["blue"], "UPDATE": "#fcd34d", "WAIT": C["amber"], "PATH": C["amber"],
                  "REJECT": C["rose"]}
        rows = {True: [-1e9, -1e9], False: [-1e9, -1e9]}
        last_x, shift = -1e9, 0
        for m in (m for m in sim.log if m["type"] != "EVENT" and m["t"] >= t0 - 0.5):
            x = x_of(m["t"])
            shift = shift + 1 if x - last_x < self.px(6) + shift * self.px(6) else 0
            last_x = x
            x += shift * self.px(6)
            up = m["who"] == "V→I"
            name = m["text"].split()[1].split("(")[0] if m["type"] == "AVOID_RESPONSE" else names.get(m["type"], m["type"])
            col = C["rose"] if m["lost"] else colors.get(name, C["amber"])
            ys, ye = (yb, ya) if up else (ya, yb)
            xe = x + self.px(22)
            if m["lost"]:
                xm, ym = (x + xe) / 2, (ys + ye) / 2
                sq.create_line(x, ys, xm, ym, fill=col, width=self.px(2), dash=(3, 3))
                sq.create_text(xm + self.px(6), ym, text="✕", fill=col, font=self.f_head)
            else:
                sq.create_line(x, ys, xe, ye, fill=col, width=self.px(2), arrow="last", arrowshape=(7, 9, 3))
            text = name + (" ✕" if m["lost"] else "")
            row = 0 if rows[up][0] < xe - self.px(2) else (1 if rows[up][1] < xe - self.px(2) else None)
            if row is None:
                continue
            if up:
                ty = ya - self.px(12) - row * self.px(13)
            else:
                ty = yb + self.px(12) + row * self.px(13)
            tid = sq.create_text(xe - self.px(4), ty, text=text, anchor="w", font=self.f_tiny, fill=col)
            rows[up][row] = sq.bbox(tid)[2] + self.px(4)
        sq.create_line(x_of(sim.t), ya - self.px(6), x_of(sim.t), yb + self.px(6), fill=C["muted"])

    def _draw_cards(self):
        sim, v = self.sim, self.sim.vehicle
        if sim.crash:
            self.vcard.set_state("Crashed", C["rose"])
        else:
            self.vcard.set_state(VEH_TEXT[v.state], STATE_COLOR.get(v.state, C["text"]))
        d = v.dist_to_zone()
        self.vcard.set("speed", "%5.1f km/h" % (v.ego.v * 3.6))
        self.vcard.set("position", "x %6.1f   y %5.2f m" % (v.ego.x, v.ego.y))
        self.vcard.set("zone ahead", "-" if d is None or d < 0 else "%5.1f m" % d)
        req = ("#%d  retry %d" % (v.req_id, v.retries)) if v.req_id else "-"
        if v.path_id:
            req += "  ·  path %d rev %d" % (v.path_id, v.path_rev)
        self.vcard.set("request", req)
        self.vcard.set("MRM", ("%d × %s" % (v.mrm_count, v.mrm_reason)) if v.mrm_count else "-")
        if sim.infra is not None:
            inf = sim.infra
            self.icard.set_state(INFRA_TEXT.get(inf.state, inf.state), INFRA_COLOR.get(inf.state, C["text"]))
            objs = inf.world.sensed(sim.t)
            self.icard.set("perceived", "%d object%s" % (len(objs), "" if len(objs) == 1 else "s"))
            r = inf.last_response or {}
            self.icard.set("response", "%s%s%s" % (r.get("status", "-"), (" (%s)" % r["reason"]) if r.get("reason") else "",
                                                  ("  · rev %d" % r["rev"]) if r.get("rev") else ""))
            self.icard.set("candidates", "%d / %d feasible" % (r.get("n_feasible", 0), r.get("n_candidates", 0))
                           if r else "-")
            if r.get("status") == "PATH":
                self.icard.set("path", "offset %.2f m · %.1f m/s² · %s" % (
                    r["max_offset"], r["peak_lat"], ("fused ×%d" % r["n_fused"]) if r.get("fused") else "single best"))
            elif not r:
                self.icard.set("path", "-")
            self.icard.set("alert", "stopped vehicle @ x %.0f m" % inf.alerts[0]["x"] if inf.alerts else "-")
        else:
            r = v.response or {}
            self.icard.set_state("Remote RSU", C["blue"])
            self.icard.set("response", r.get("status", "-"))
        self._draw_safety()
        up = sim.veh_link.up
        ok = up and v.infra_alive()
        self.icard.set("V2I link", "%s  ·  tx %d  rx %d  lost %d" % ("connected" if ok else ("LOST" if not up else "waiting"),
                                                                 sim.veh_link.tx, sim.veh_link.rx, sim.veh_link.dropped),
                       C["green"] if ok else C["rose"])

    def _draw_safety(self):
        sim, m = self.sim, self.sim.metrics
        for name, key in SAFETY_ROWS:
            val = m[key]
            label, limit, sign = LIMITS[key]
            if val in (math.inf, -math.inf):
                self.scard.set(name, "-", C["muted"])
                continue
            unit = " m/s²" if key == "peak_lat_acc" else " m"
            bad = key in sim.violations
            warn = not bad and val * sign < (limit + 0.5 * sign) * sign
            col = C["rose"] if bad else (C["amber"] if warn else C["green"])
            self.scard.set(name, "%6.2f%s%s" % (val, unit, "   ✕ " + label if bad else ""), col)
        n = len(sim.violations)
        self.scard.set_state("All Clear" if n == 0 else "%d Violation%s" % (n, "" if n == 1 else "s"),
                           C["green"] if n == 0 else C["rose"])
        if self.infra_addr is not None:
            self.scard.set("reference", "n/a (remote RSU)", C["muted"])
        elif all(self.features.values()):
            self.scard.set("reference", "= current (all features on)", C["muted"])
        else:
            ref = self.ref
            if ref is None:
                self.scard.set("reference", "-", C["muted"])
            elif ref["status"] == "PATH":
                self.scard.set("reference", "PATH  offset %.2f m  %.1f m/s²" % (ref["max_offset"], ref["peak_lat"]), C["ref"])
            else:
                why = ref.get("reason", "")
                self.scard.set("reference", "%s (%s)" % (ref["status"], why if len(why) < 26 else why[:24] + "…"), C["amber"])

    def _draw_log(self):
        log = self.sim.log
        if self.log_shown >= len(log):
            return
        for m in log[self.log_shown:]:
            tag = "LOST" if m["lost"] else m["who"]
            kind = "" if m["type"] == "EVENT" else m["type"] + "  "
            self.log.insert("end", "%6.1f " % m["t"], "T")
            self.log.insert("end", "%-5s %s%s%s\n" % (m["who"], kind, m["text"], "  [LOST]" if m["lost"] else ""), tag)
        self.log_shown = len(log)
        self.log.see("end")


def enable_dpi_awareness():
    if sys.platform == "win32":
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass


def run(scenario_key="S1", infra_addr=None, speed=2, autostart=False, screenshot=None, at=None, disabled=()):
    enable_dpi_awareness()
    root = tk.Tk()
    app = App(root, scenario_key, infra_addr, speed)
    if disabled and infra_addr is None:
        for k in disabled:
            app.features[k] = False
            app.feat_chips[k].set(False)
        app.reset()
    if screenshot:
        app.advance_to(at or 0.0)
        app.running = False
        root.geometry("+0+0")
        root.attributes("-topmost", True)
        root.lift()
        root.focus_force()
        root.update()
        root.after(1500, lambda: _grab(root, app, screenshot))
    elif autostart:
        app.toggle()
    root.mainloop()


def _grab(root, app, path):
    from PIL import ImageGrab
    app.draw()
    root.update()
    x, y = root.winfo_rootx(), root.winfo_rooty()
    w, h = root.winfo_width(), root.winfo_height()
    ImageGrab.grab(bbox=(x, y, x + w, y + h)).save(path)
    root.destroy()
