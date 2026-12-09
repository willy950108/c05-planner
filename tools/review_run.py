#!/usr/bin/env python3
"""Turn a saved run record (~/c05/runs/run_*.json) into an SVG of the path plus
a short text summary, so we can discuss each practice run.
usage: python3 review_run.py run_20261211_101500_a1.json [out.svg]"""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "c05_planner"))
from c05_planner.field import Field  # noqa: E402
from c05_planner.cli import svg  # noqa: E402

rec = json.load(open(sys.argv[1]))
out = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(sys.argv[1])[0] + ".svg"
bottles = [(b["color"], b["x"], b["y"]) for b in rec["status"].get("bottles", [])
           if b.get("color") in ("blue", "red", "yellow", "green")]
svg(rec["trace"], bottles, Field(), out)
tr = rec["trace"]
dist = sum(((b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2) ** 0.5 for a, b in zip(tr, tr[1:]))
dur = tr[-1][0] - tr[0][0] if len(tr) > 1 else 0
print("mode %s start %s attempt %s" % (rec["mode"], rec["start"], rec["attempt"]))
print("score %s  time %.1f s  distance %.2f m  mean speed %.3f m/s" % (
    rec["status"].get("score"), dur, dist, dist / dur if dur else 0))
print("watchdog escapes %s  line fixes %s  layout %s" % (rec["watchdog_escapes"], rec["line_fixes"], rec["layout"]))
hits = [e for e in rec["events"] if e[4] in ("hit_pending", "fallen")]
print("hits/fallen events: %d" % len(hits))
for t, msg in rec["log"]:
    print("  %6s  %s" % (t, msg))
print("svg:", out)
