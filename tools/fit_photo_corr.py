#!/usr/bin/env python3
"""Fit the v0.3.12 photo correction from the Pi's photo_vs_camera.csv.

  python3 tools/fit_photo_corr.py photo_vs_camera.csv
prints the two params to pass to the planner:
  photo_corr_x:="ax,bx"  photo_corr_y:="ay,by"
CSV columns: run,plan,id,color,state,seen,conf,photo_x,photo_y,cam_x,cam_y,...
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "c05_planner"))
from c05_planner.photo_corr import fit_csv  # noqa: E402

r = fit_csv(sys.argv[1])
print("standing bottles used: %d from runs %s" % (r["n"], ",".join(r["runs"])))
print("x' = %.4f + %.4f x" % r["x"])
print("y' = %.4f + %.4f y" % r["y"])
for run, (a, b) in r["jackknife"].items():
    print("  leave run %s out: bx %.3f by %.3f" % (run, a, b))
print("yellow error before %s cm" % [round(100 * e) for e in r["yellow_err_before"]])
print("yellow error after  %s cm" % [round(100 * e) for e in r["yellow_err_after"]])
print('photo_corr_x:="%.4f,%.4f" photo_corr_y:="%.4f,%.4f"' % (r["x"] + r["y"]))
