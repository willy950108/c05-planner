"""C05 field geometry (meters). Origin bottom-left, +x right, +y up, yaw CCW from +x.

Default numbers follow the map the team confirmed on 2026-12-09
(artifact 建立比賽場地座標地圖). Every number can be overridden from a JSON file.
"""
import json
import math

DEFAULT_FIELD = {
    "width": 3.60,
    "height": 2.00,
    "line_half_width": 0.01,
    # segments that must never be fully crossed (centerlines)
    "segments": {
        "S1": [0.30, 1.50, 0.30, 2.00],   # TL start wall
        "S2": [3.10, 0.30, 3.60, 0.30],   # BR start wall
        "O1": [3.10, 1.50, 3.10, 2.00],   # TR obstacle zone
        "O2": [3.35, 1.50, 3.60, 1.50],
        "O3": [0.50, 0.00, 0.50, 0.50],   # BL obstacle zone
        "O4": [0.00, 0.50, 0.10, 0.50],
        "O5": [0.40, 0.50, 0.50, 0.50],
        "W1": [0.25, 0.85, 0.25, 1.15],
        "W2": [3.00, 1.05, 3.30, 1.05],
    },
    "circle": [1.80, 1.00, 0.30],
    "diamonds": [[1.80, 1.84], [1.80, 0.16]],     # crossable, yellow priors
    "diamond_half_diagonal": 0.16,
    # obstacle zones: bounds [x0,y0,x1,y1] and a viewpoint at the mouth looking in
    "zones": [
        {"name": "BL", "bounds": [0.0, 0.0, 0.50, 0.50], "view": [0.25, 0.62, -90]},
        {"name": "TR", "bounds": [3.10, 1.50, 3.60, 2.00], "view": [3.225, 1.38, 90]},
    ],
    # Mode A sweep lap (cyclic, counter-clockwise from the TL start). [x, y, look_yaw_deg|null]
    # look_yaw only where the robot must turn to look into an obstacle zone.
    "lap": [
        [0.15, 1.30, None], [0.25, 0.66, -90], [0.85, 0.35, None], [1.80, 0.20, None],
        [2.65, 0.45, None], [2.85, 0.85, None], [3.225, 1.36, 90], [2.70, 1.66, None],
        [1.80, 1.80, None], [0.95, 1.62, None], [0.80, 1.05, None], [1.25, 0.62, None],
        [2.40, 1.12, None], [1.30, 1.38, None],
    ],
    "lap_entry": {"left": [0, 1], "right": [4, -1]},   # first index, direction
    "starts": {
        "left": [0.15, 1.75, -90],    # ruler-placed, recommended
        "right": [3.33, 0.18, 180],   # team-measured ruler pose (frame = outer edge of the 2 cm lines)
    },
}

RULES = {
    "values": {"blue": 1, "red": 2, "yellow": 3, "green": 3},
    "counts": {"blue": 15, "red": 6, "yellow": 2, "green": 2},
    "red_bonus": 3,
    "run_time": 60.0,
}


def seg_point_dist(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / L2))
    cx, cy = x1 + t * dx, y1 + t * dy
    return math.hypot(px - cx, py - cy)


def _orient(ax, ay, bx, by, cx, cy):
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def segments_intersect(p1, p2, q1, q2):
    d1 = _orient(*q1, *q2, *p1)
    d2 = _orient(*q1, *q2, *p2)
    d3 = _orient(*p1, *p2, *q1)
    d4 = _orient(*p1, *p2, *q2)
    return (d1 * d2 < 0) and (d3 * d4 < 0)


def footprint_corners(x, y, yaw, fp):
    """fp = (front, back, half_width)."""
    f, b, w = fp
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for lx, ly in ((f, w), (f, -w), (-b, -w), (-b, w)):
        pts.append((x + c * lx - s * ly, y + s * lx + c * ly))
    return pts


# IR sensor positions relative to the wheel axle (forward, left), measured by
# the team 2026-12-06 (ir_layout_measured.json). Their Guard latches a
# permanent stop when any of these reads black on an inner line.
IR_POINTS = ((0.05, 0.04), (0.05, -0.04), (-0.105, 0.035), (-0.11, -0.03))


def convert_team_field(d):
    """Team c05/field.json (meters, walls + gate_walls) -> our cfg."""
    segs = {}
    for i, w in enumerate(d.get("walls", [])):
        segs["W%d" % i] = list(w)
    for i, w in enumerate(d.get("gate_walls", [])):
        segs["G%d" % i] = list(w)
    zones = []
    for i, g in enumerate(d.get("gates", [])):
        mx, my = g["mouth"]
        h = g["heading_deg"]
        back = -0.12 if h < 0 else 0.12
        zones.append({"name": "Z%d" % i, "bounds": g["bounds"], "view": [mx, my - back, h]})
    cfg = dict(DEFAULT_FIELD)
    cfg.update({"width": d["width"], "height": d["height"],
                "line_half_width": d.get("black_line_width", 0.02) / 2,
                "segments": segs, "circle": d["circle"], "diamonds": d["diamonds"],
                "diamond_half_diagonal": d.get("diamond_half_diagonal", 0.15),
                "zones": zones or DEFAULT_FIELD["zones"]})
    st = d.get("starts")
    if st:
        cfg["starts"] = st
    return cfg


class Field:
    def __init__(self, cfg=None, footprint=(0.11, 0.13, 0.11),
                 seg_margin=0.07, border_margin=0.05, circle_margin=0.04,
                 circle_mode="line", ir_safe=False, ir_points=IR_POINTS):
        cfg = dict(DEFAULT_FIELD if cfg is None else cfg)
        self.cfg = cfg
        self.W = cfg["width"]
        self.H = cfg["height"]
        self.lhw = cfg.get("line_half_width", 0.01)
        self.segments = {k: tuple(v) for k, v in cfg["segments"].items()}
        self.circle = tuple(cfg["circle"])
        # v0.3.12 photo-map correction (photo_corr.py); node params override
        from . import photo_corr as _pc
        self.photo_corr = {"on": True, "x": _pc.DEFAULT_X, "y": _pc.DEFAULT_Y,
                           "yellow_at": _pc.YELLOW_AT, "yellow_snap_r": 0.25, "clamp": 0.15}
        self.diamonds = [tuple(d) for d in cfg["diamonds"]]
        self.zones = cfg["zones"]
        self.starts = cfg["starts"]
        self.lap = cfg.get("lap", DEFAULT_FIELD["lap"])
        self.lap_entry = cfg.get("lap_entry", DEFAULT_FIELD["lap_entry"])
        self.fp = tuple(footprint)
        self.seg_margin = seg_margin
        self.border_margin = border_margin
        self.circle_margin = circle_margin
        self.circle_mode = circle_mode
        self.ir_safe = ir_safe
        self.ir_points = ir_points
        if ir_safe:  # keep the center further away so pivots do not sweep IR over a line
            self.seg_margin = max(seg_margin, 0.07)

    @classmethod
    def from_json(cls, path, **kw):
        with open(path) as f:
            d = json.load(f)
        if "walls" in d and "segments" not in d:
            d = convert_team_field(d)
        return cls(d, **kw)

    def ir_ok(self, x, y, yaw, slack=0.012, allow_diamond=True):
        """True if no IR sensor would read black (inner lines, circle, frame;
        diamonds count only when allow_diamond is False)."""
        if not self.ir_safe:
            return True
        c, s = math.cos(yaw), math.sin(yaw)
        for fx, ly in self.ir_points:
            px, py = x + c * fx - s * ly, y + s * fx + c * ly
            if not (0.025 < px < self.W - 0.025 and 0.025 < py < self.H - 0.025):
                return False
            for sg in self.segments.values():
                if seg_point_dist(px, py, *sg) < self.lhw + slack:
                    return False
            cx, cy, r = self.circle
            if abs(math.hypot(px - cx, py - cy) - r) < self.lhw + slack:
                return False
            if not allow_diamond:
                hd = self.cfg.get("diamond_half_diagonal", 0.16)
                for dx, dy in self.diamonds:
                    if abs(abs(px - dx) + abs(py - dy) - hd) < (self.lhw + slack) * 1.42:
                        return False
        return True

    def nearest_line_point(self, px, py, diamonds=True):
        """Closest point on any painted black line (walls, circle, diamond
        outlines, outer frame). Returns (qx, qy, dist)."""
        best = (px, py, 1e9)
        lines = list(self.segments.values()) + [
            (0, self.lhw, self.W, self.lhw), (0, self.H - self.lhw, self.W, self.H - self.lhw),
            (self.lhw, 0, self.lhw, self.H), (self.W - self.lhw, 0, self.W - self.lhw, self.H)]
        hd = self.cfg.get("diamond_half_diagonal", 0.16)
        for dx, dy in (self.diamonds if diamonds else []):
            v = [(dx, dy + hd), (dx + hd, dy), (dx, dy - hd), (dx - hd, dy)]
            lines += [(v[i][0], v[i][1], v[(i + 1) % 4][0], v[(i + 1) % 4][1]) for i in range(4)]
        for x1, y1, x2, y2 in lines:
            ddx, ddy = x2 - x1, y2 - y1
            L2 = ddx * ddx + ddy * ddy
            t = max(0.0, min(1.0, ((px - x1) * ddx + (py - y1) * ddy) / L2))
            qx, qy = x1 + t * ddx, y1 + t * ddy
            d = math.hypot(px - qx, py - qy)
            if d < best[2]:
                best = (qx, qy, d)
        cx, cy, r = self.circle
        dc = math.hypot(px - cx, py - cy)
        if dc > 1e-6 and abs(dc - r) < best[2]:
            best = (cx + (px - cx) * r / dc, cy + (py - cy) * r / dc, abs(dc - r))
        return best

    def ir_black(self, x, y, yaw):
        """Simulated IR readings at a TRUE pose."""
        c, s = math.cos(yaw), math.sin(yaw)
        out = []
        for fx, ly in self.ir_points:
            px, py = x + c * fx - s * ly, y + s * fx + c * ly
            out.append(self.nearest_line_point(px, py)[2] <= self.lhw)
        return out

    def pivot_clearance(self, x, y, slack=0.012):
        """>0 if the robot can turn a full circle here with every IR sensor
        staying off the lines (needed because the Guard cannot reverse)."""
        r_ir = max(math.hypot(a, b) for a, b in self.ir_points)
        m = min(x - 0.025, self.W - 0.025 - x, y - 0.025, self.H - 0.025 - y)
        for sg in self.segments.values():
            m = min(m, seg_point_dist(x, y, *sg) - self.lhw)
        cx, cy, r = self.circle
        m = min(m, abs(math.hypot(x - cx, y - cy) - r) - self.lhw)
        return m - r_ir - slack

    def pose_ok(self, x, y, yaw, allow_diamond=True):
        return self.hard_ok(x, y) and self.ir_ok(x, y, yaw, allow_diamond=allow_diamond)

    # ---- legality of the robot CENTER (used by the path planner) ----
    def clearance(self, x, y):
        """>0 means the center point is legal; value is the slack in meters."""
        m = min(x - self.border_margin, self.W - self.border_margin - x,
                y - self.border_margin, self.H - self.border_margin - y)
        need = self.lhw + self.seg_margin
        for s in self.segments.values():
            m = min(m, seg_point_dist(x, y, *s) - need)
        cx, cy, r = self.circle
        d = math.hypot(x - cx, y - cy)
        if self.circle_mode == "line":
            m = min(m, abs(d - r) - need) if d >= r else min(m, -(r - d))
        else:  # only forbid the region where the whole robot could be inside
            m = min(m, d - (r - math.hypot(self.fp[0], self.fp[2]) + self.circle_margin))
        return m

    def hard_ok(self, x, y, slack=0.012):
        """Last-resort check used by the controller: center must stay clear of
        every line by `slack` (much tighter than the planner margin)."""
        if not (0.02 < x < self.W - 0.02 and 0.02 < y < self.H - 0.02):
            return False
        for s in self.segments.values():
            if seg_point_dist(x, y, *s) < self.lhw + slack:
                return False
        cx, cy, r = self.circle
        d = math.hypot(x - cx, y - cy)
        if self.circle_mode == "line" and d < r + self.lhw + slack:
            return False
        if self.circle_mode != "line":
            # v0.3.9: orthographic rule; keep the believed pose far enough from
            # 'whole robot inside' to cover the current position uncertainty
            near = math.hypot(min(self.fp[0], self.fp[1]), self.fp[2])
            if d < r - near + getattr(self, "pose_unc", 0.0):
                return False
        return True

    def legal(self, x, y):
        return self.clearance(x, y) > 0

    def segment_legal(self, a, b, step=0.01):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        for i in range(n + 1):
            t = i / n
            if not self.legal(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])):
                return False
        return True

    # ---- referee-style judgement on a footprint (used by sim / self-check) ----
    def footprint_out(self, x, y, yaw, prev_center=None):
        """Returns reason string if the robot is out, else None.
        prev_center: center at the previous step; a center crossing of a line
        segment is treated as the start of a full crossing (conservative)."""
        corners = footprint_corners(x, y, yaw, self.fp)
        if all(not (0 <= px <= self.W and 0 <= py <= self.H) for px, py in corners):
            return "outside frame"
        cx, cy, r = self.circle
        if all(math.hypot(px - cx, py - cy) < r for px, py in corners):
            return "inside circle"
        for name, s in self.segments.items():
            a, b = (s[0], s[1]), (s[2], s[3])
            # whole footprint on the far side is checked by the caller via crossing
            if prev_center is not None and segments_intersect(prev_center, (x, y), a, b):
                return "crossed " + name
        return None

    def in_zone(self, x, y):
        for z in self.zones:
            x0, y0, x1, y1 = z["bounds"]
            if x0 <= x <= x1 and y0 <= y <= y1:
                return z["name"]
        return None
