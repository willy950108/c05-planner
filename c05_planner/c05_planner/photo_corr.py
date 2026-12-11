"""v0.3.12 photo-map correction (param photo_correct).

The team's field photos are wide-angle and always shot from the same side,
so photo-tool positions carry a repeatable error: the map comes out
stretched (top-row bottles land outside the top edge, the top yellow lands
8-20 cm above its diamond, the bottom-left green too deep in the corner).

Correction, per axis:  x' = ax + bx*x,  y' = ay + by*y,  then
  * yellows within yellow_snap_r of a diamond centre are put on it,
  * bottles up to prior_clamp outside the field are pulled just inside
    (before v0.3.12 they were DROPPED, e.g. 4 top bottles of plan D).

Fit (tools/fit_photo_corr.py, from the photo_vs_camera.csv of map runs):
  * slopes bx, by from photo vs camera WITHIN each run, so the robot's
    per-run pose offset (e.g. run 41 +11 cm in x) cannot leak in;
  * offsets ax, ay from the yellows, whose true spots are known
    (diamond centres), not from the camera.
Runs 41-44 (45 standing bottles): bx 0.957 (0.94-0.97 leaving any run
out), by 0.930 (0.915-0.944); yellows alone give by 0.921.
"""
import math

DEFAULT_X = (0.065, 0.957)
DEFAULT_Y = (0.0049, 0.930)
YELLOW_AT = ((1.80, 0.18), (1.80, 1.82))
BOTTLE_R = 0.035


def parse_pair(s, default):
    try:
        a, b = [float(v) for v in str(s).split(",")]
        return a, b
    except (TypeError, ValueError):
        return default


def parse_points(s, default=YELLOW_AT):
    try:
        pts = [tuple(float(v) for v in p.split(",")) for p in str(s).split(";") if p.strip()]
        return tuple(pts) if pts and all(len(p) == 2 for p in pts) else default
    except ValueError:
        return default


def correct(color, x, y, cfg, W, H):
    """cfg: dict(on, x=(a,b), y=(a,b), yellow_at, yellow_snap_r, clamp).
    Returns (x, y, note) or None when the bottle is too far out to use."""
    note = ""
    if cfg.get("on"):
        ax, bx = cfg.get("x", DEFAULT_X)
        ay, by = cfg.get("y", DEFAULT_Y)
        x, y = ax + bx * x, ay + by * y
        if color == "yellow" and cfg.get("yellow_snap_r", 0) > 0:
            p = min(cfg.get("yellow_at", YELLOW_AT), key=lambda p: math.hypot(p[0] - x, p[1] - y))
            if math.hypot(p[0] - x, p[1] - y) <= cfg["yellow_snap_r"]:
                x, y, note = p[0], p[1], "snapped to diamond"
    clamp = cfg.get("clamp", 0.0)
    lo, hix, hiy = 0.02 + BOTTLE_R, W - 0.02 - BOTTLE_R, H - 0.02 - BOTTLE_R
    if clamp > 0:
        if not (-clamp <= x <= W + clamp and -clamp <= y <= H + clamp):
            return None
        cx, cy = min(max(x, lo), hix), min(max(y, lo), hiy)
        if (cx, cy) != (x, y):
            note = (note + " " if note else "") + "clamped %.0f cm" % (100 * math.hypot(cx - x, cy - y))
        x, y = cx, cy
    elif not (0 <= x <= W and 0 <= y <= H):
        return None
    return x, y, note


def fit_csv(path, yellow_at=YELLOW_AT, min_seen=10):
    """Fit (ax,bx),(ay,by) from the Pi's photo_vs_camera.csv. Returns dict."""
    import csv
    import statistics as st
    rows = list(csv.DictReader(open(path, encoding="utf-8-sig")))
    std = [r for r in rows if r["state"] in ("upright", "hit_pending")
           and int(r["seen"]) >= min_seen and r["color"] != "yellow"]
    for r in rows:
        for k in ("photo_x", "photo_y", "cam_x", "cam_y"):
            r[k] = float(r[k])

    def slope(ax, rs):
        num = den = 0.0
        for run in set(r["run"] for r in rs):
            s = [r for r in rs if r["run"] == run]
            if len(s) < 3:
                continue
            mp = st.mean(r["photo_" + ax] for r in s)
            mc = st.mean(r["cam_" + ax] for r in s)
            num += sum((r["photo_" + ax] - mp) * (r["cam_" + ax] - mc) for r in s)
            den += sum((r["photo_" + ax] - mp) ** 2 for r in s)
        return num / den if den else 1.0

    bx, by = slope("x", std), slope("y", std)
    runs = sorted(set(r["run"] for r in std))
    jack = {run: (slope("x", [r for r in std if r["run"] != run]),
                  slope("y", [r for r in std if r["run"] != run])) for run in runs}
    # offsets from yellows: true spot = nearest diamond centre
    ys = {}
    for r in rows:
        if r["color"] == "yellow":
            ys[(r["plan"], r["id"])] = (r["photo_x"], r["photo_y"])
    px, tx, py, ty = [], [], [], []
    for (x, y) in ys.values():
        p = min(yellow_at, key=lambda p: math.hypot(p[0] - x, p[1] - y))
        px.append(x); tx.append(p[0]); py.append(y); ty.append(p[1])
    ax = st.mean(t - bx * p for p, t in zip(px, tx)) if px else 0.0
    ay = st.mean(t - by * p for p, t in zip(py, ty)) if py else 0.0
    yres = [math.hypot(ax + bx * x - a, ay + by * y - b) for x, a, y, b in zip(px, tx, py, ty)]
    yraw = [math.hypot(x - a, y - b) for x, a, y, b in zip(px, tx, py, ty)]
    return {"x": (ax, bx), "y": (ay, by), "n": len(std), "runs": runs, "jackknife": jack,
            "yellow_err_before": yraw, "yellow_err_after": yres}
