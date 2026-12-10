#!/usr/bin/env python3
"""One run -> PNG (planned route, driven path, bottle outcome) + JSON summary line.
usage: run_report.py BAG_DIR OUT_PNG "TITLE" [settings text]"""
import json, math, sys
from collections import Counter
import cv2, numpy as np
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState

bag, out, title = sys.argv[1], sys.argv[2], sys.argv[3]
settings = sys.argv[4] if len(sys.argv) > 4 else ""
S, M = 2.6, 40
COL = {"blue": (200, 120, 30), "red": (40, 40, 220), "yellow": (0, 200, 230), "green": (60, 170, 60), "fallen": (120, 120, 120)}
START = {"right": (3.35, 0.15, math.pi), "left": (0.25, 1.85, 0.0)}


def P(x, y):
    return int(M + x * 100 * S), int(M + (200 - y * 100) * S)


r = SequentialReader()
r.open(StorageOptions(uri=bag, storage_id="sqlite3"), ConverterOptions("", ""))
st, g, od, bat, cmd = [], [], [], [], []
while r.has_next():
    t, d, ts = r.read_next(); ts *= 1e-9
    if t == "/c05/planner_status":
        try: st.append((ts, json.loads(deserialize_message(d, String).data)))
        except ValueError: pass
    elif t == "/c05/v5/guard":
        try: g.append(json.loads(deserialize_message(d, String).data))
        except ValueError: pass
    elif t == "/odom":
        m = deserialize_message(d, Odometry); q = m.pose.pose.orientation
        od.append((ts, m.pose.pose.position.x, m.pose.pose.position.y,
                   math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), m.twist.twist.linear.x))
    elif t == "/c05/v5/cmd_vel":
        cmd.append(ts)
    elif t == "/battery_state":
        bat.append(deserialize_message(d, BatteryState).voltage)

run = [(t, s) for t, s in st if s.get("state") == "running"]
summ = {"title": title, "settings": settings, "bag": bag.rstrip("/").split("/")[-1]}
if not run:
    summ["note"] = "no running status in bag"; print(json.dumps(summ, ensure_ascii=False)); sys.exit()
t0, t1 = run[0][0], run[-1][0]
last = run[-1][1]
side = "right"
# odom trajectory anchored at start pose (works for every planner version)
o0 = min(od, key=lambda x: abs(x[0] - t0))
sx, sy, syaw = START[side]
def to_field(x, y):
    dx, dy = x - o0[1], y - o0[2]
    c, s = math.cos(-o0[3]), math.sin(-o0[3]); lx, ly = c * dx - s * dy, s * dx + c * dy
    c, s = math.cos(syaw), math.sin(syaw); return sx + c * lx - s * ly, sy + s * lx + c * ly
odtr = [to_field(x, y) for t, x, y, _, _ in od if t0 <= t <= t1]
potr = [tuple(s["pose"][:2]) for _, s in run if s.get("pose")]
first_route = run[0][1].get("route", [])
bottles = last.get("bottles", [])
fallen = [b for b in bottles if b.get("state") == "fallen"]
prev, hits = {}, []
for t, s in run:
    for b in s.get("bottles", []):
        k = b.get("label") or b.get("id")
        if b.get("state") == "fallen" and prev.get(k) != "fallen":
            hits.append(round(t - t0, 1))
        prev[k] = b.get("state")
# flip-flops: target goes back to a bottle it switched away from without hitting it
flips, seq = 0, []
for t, s in run:
    tg = s.get("target") or {}
    if tg.get("kind") != "bottle": continue
    k = (tg.get("color"), round(tg.get("x", 0), 1), round(tg.get("y", 0), 1))
    if not seq or seq[-1] != k:
        if len(seq) >= 2 and seq[-2] == k: flips += 1
        seq.append(k)
# false "missing": a bottle marked missing that later shows up again
false_missing, st_hist = 0, {}
for t, s in run:
    for b in s.get("bottles", []):
        k = b.get("label") or b.get("id"); h = st_hist.setdefault(k, [])
        if not h or h[-1] != b.get("state"): h.append(b.get("state"))
for h in st_hist.values():
    for a, b2 in zip(h, h[1:]):
        if a == "missing" and b2 in ("upright", "hit_pending", "fallen"): false_missing += 1
c = [x for x in cmd if t0 <= x <= t1]
v = [x[4] for x in od if t0 <= x[0] <= t1]
gr = Counter(x.get("reason") for x in g)
summ.update({
    "mode": last.get("mode"), "score": last.get("score"), "states": last.get("states"),
    "fallen": len(fallen), "first_hit_s": hits[0] if hits else None,
    "s_per_hit": round((hits[-1] - hits[0]) / (len(hits) - 1), 1) if len(hits) > 1 else None,
    "mean_v": round(sum(v) / len(v), 3) if v else None, "cmd_hz": round(len(c) / (t1 - t0), 1),
    "tracks_max": max((s.get("tracks", 0) or 0) for _, s in run),
    "min_center_m": round(min(math.hypot(x - 1.8, y - 1.0) for x, y in (potr or odtr)), 2),
    "guard": dict(gr.most_common(3)), "battery_v": [round(bat[0], 2), round(min(bat), 2)] if bat else None,
    "planned_nodes": len(first_route), "target_flips": flips, "false_missing": false_missing,
})
# draw
img = np.full((int(200 * S + 2 * M + 70), int(360 * S + 2 * M), 3), 255, np.uint8)
cv2.rectangle(img, P(0, 2), P(3.6, 0), (0, 0, 0), 2)
cv2.circle(img, P(1.8, 1.0), int(30 * S), (0, 0, 0), 1)
for dx, dy in ((1.80, 1.84), (1.80, 0.16)):
    x, y = P(dx, dy); h = int(8 * S)
    cv2.polylines(img, [np.array([(x, y - h), (x + h, y), (x, y + h), (x - h, y)])], True, (0, 0, 0), 1)
pts = [P(sx, sy)] + [P(n[2], n[3]) for n in first_route if len(n) >= 4]
for a, b in zip(pts, pts[1:]):
    cv2.line(img, a, b, (170, 170, 170), 1, cv2.LINE_AA)
for i, n in enumerate([n for n in first_route if len(n) >= 4]):
    x, y = P(n[2], n[3]); cv2.putText(img, str(i + 1), (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (110, 110, 110), 1)
for tr, colr in ((odtr, (255, 160, 0)), (potr, (255, 0, 255))):
    q = [P(x, y) for x, y in tr]
    for a, b in zip(q, q[1:]):
        cv2.line(img, a, b, colr, 2, cv2.LINE_AA)
for b in bottles:
    x, y = P(b["x"], b["y"]); colr = COL.get(b.get("color"), (0, 0, 0)); stt = b.get("state")
    if stt == "fallen": cv2.circle(img, (x, y), 8, colr, -1)
    elif stt == "missing": cv2.circle(img, (x, y), 8, (160, 160, 160), 1)
    else: cv2.circle(img, (x, y), 8, colr, 2)
    if b.get("attempts", 0) > 0 and stt != "fallen":
        cv2.drawMarker(img, (x, y), (0, 0, 0), cv2.MARKER_TILTED_CROSS, 18, 2)
cv2.circle(img, P(sx, sy), 6, (0, 0, 0), -1)
cv2.putText(img, "%s   planner score %s   knocked %d   %s" % (title, last.get("score"), len(fallen), settings),
            (M, M - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 2)
yl = int(200 * S + 2 * M) + 20
cv2.putText(img, "filled=knocked  ring=up  grey ring=missing  X=tried, missed  grey line+numbers=planned order  magenta=planner pose  orange=raw odom",
            (M, yl), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
cv2.putText(img, "mean v %.3f m/s   %s s/hit   cmd %s Hz   tracks max %s   battery %s" % (
    summ["mean_v"] or 0, summ["s_per_hit"], summ["cmd_hz"], summ["tracks_max"], summ["battery_v"]),
    (M, yl + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
cv2.imwrite(out, img)
print(json.dumps(summ, ensure_ascii=False))
