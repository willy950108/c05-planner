#!/usr/bin/env python3
"""time_split.py BAG... : how the 60 s were spent (driving / turning in place / stopped), from /cmd_vel,
plus per-target timeline from /c05/planner_status."""
import json, sys
from rclpy.serialization import deserialize_message
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import String

for bag in sys.argv[1:]:
    r = SequentialReader()
    r.open(StorageOptions(uri=bag, storage_id="sqlite3"), ConverterOptions("", ""))
    cmds, sts = [], []
    while r.has_next():
        t, d, ts = r.read_next()
        if t == "/cmd_vel":
            m = deserialize_message(d, Twist); cmds.append((ts / 1e9, m.linear.x, m.angular.z))
        elif t == "/c05/planner_status":
            try: sts.append((ts / 1e9, json.loads(deserialize_message(d, String).data)))
            except Exception: pass
    run = [s for s in sts if s[1].get("state") == "running"]
    if not run: print(bag, "no running"); continue
    t0, t1 = run[0][0], run[-1][0]
    c = [x for x in cmds if t0 <= x[0] <= t1]
    drive = turn = stop = arc = 0.0
    for (ta, v, w), (tb, _, _) in zip(c, c[1:]):
        dt = min(tb - ta, 0.2)
        if abs(v) < 0.02 and abs(w) < 0.05: stop += dt
        elif abs(v) < 0.04: turn += dt
        elif abs(w) > 0.4: arc += dt
        else: drive += dt
    # target sequence
    seq, last = [], None
    for ts, s in run:
        tg = s.get("target") or {}
        k = (tg.get("kind"), tg.get("color"), round(tg.get("x", 0), 2), round(tg.get("y", 0), 2)) if tg else None
        if k != last: seq.append([round(ts - t0, 1), k]); last = k
    nf = [(ts - t0, sum(1 for b in s.get("bottles", []) if b.get("state") == "fallen")) for ts, s in run]
    seg_hit = seg_waste = 0.0; segs = []
    for i, (ta, k) in enumerate(seq):
        tb = seq[i + 1][0] if i + 1 < len(seq) else t1 - t0
        f0 = max([n for t, n in nf if t <= ta] or [0]); f1 = max([n for t, n in nf if t <= tb + 1.0] or [0])
        ok = f1 > f0
        if ok: seg_hit += tb - ta
        else: seg_waste += tb - ta
        segs.append((ta, round(tb - ta, 1), k[0] if k else None, k[1] if k else None, "HIT" if ok else "-"))
    print(json.dumps({"bag": bag.split("/")[-1], "dur": round(t1 - t0, 1), "drive_s": round(drive, 1),
                      "arc_s": round(arc, 1), "turn_in_place_s": round(turn, 1), "stopped_s": round(stop, 1),
                      "n_target_changes": len(seq), "time_on_hit_targets": round(seg_hit, 1), "time_on_no_hit_targets": round(seg_waste, 1), "segs": segs}, ensure_ascii=False))

