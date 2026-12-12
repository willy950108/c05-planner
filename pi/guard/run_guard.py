#!/usr/bin/env python3
"""Run the team's Guard (mission.v5_robot_guard, unchanged on disk) with OUR profile copy.

  python3 -B run_guard.py [--no-ir] [--profile /root/ros2_ws/c05_ours/guard/profile.json]

--no-ir : the Guard listens to /c05_ours/ir_white (always white, from ir_white.py) instead of
          /c05/ir_sensors, i.e. black lines never latch the Guard. The planner still gets the
          real IR on /c05/ir_sensors for its own pose correction.
"""
import argparse
import os
import sys

TEAM = "/root/C05-V6-fast-prepared-20261206"
ap = argparse.ArgumentParser()
ap.add_argument("--profile", default="/root/ros2_ws/c05_ours/guard/profile.json")
ap.add_argument("--no-ir", action="store_true")
a = ap.parse_args()

os.chdir(TEAM)                 # profile paths inside are relative to the team dir
sys.path.insert(0, TEAM)
import rclpy  # noqa: E402

if a.no_ir:
    _init = rclpy.init

    def init_with_remap(*args, **kwargs):
        kwargs["args"] = ["--ros-args", "-r", "/c05/ir_sensors:=/c05_ours/ir_white"]
        return _init(*args, **kwargs)

    rclpy.init = init_with_remap

    # IR sensors are removed: the always-white feed is not a safety signal, so a
    # scheduling hiccup (>0.15 s) must not latch the Guard. Relax ONLY the IR
    # freshness timeout, in this process (team file on disk unchanged).
    import mission.boundary_recovery as _br
    _orig_bm_init = _br.BoundaryMonitor.__init__

    def _bm_init(self, timeout=0.15, *args, **kwargs):
        _orig_bm_init(self, 1.0, *args, **kwargs)

    _br.BoundaryMonitor.__init__ = _bm_init
    print("C05_OURS_GUARD IR freshness timeout relaxed to 1.0 s (no IR sensors)", flush=True)
    print("C05_OURS_GUARD IR ignored (listening to /c05_ours/ir_white)", flush=True)

# v0.3.14-speed (12/12, user asked): the team Guard refuses speed_mps / wheel_speed_limit_mps
# above 0.22. If OUR profile asks for more (max 0.30), relax ONLY those two upper bounds in
# this process; the team files on disk stay unchanged. Profile <= 0.22 -> nothing changes.
import json as _json  # noqa: E402
_prof = _json.load(open(a.profile))
_cap = max(float(_prof.get("speed_mps", 0.0)), float(_prof.get("wheel_speed_limit_mps", 0.0)))
if _cap > 0.22:
    _cap = min(_cap, 0.30)
    import mission.v5_core as _core  # noqa: E402
    _orig_req = _core.require_number

    def _req(value, low, high, name):
        if name in ("SPEED", "WHEEL_SPEED_LIMIT") and high == .22:
            high = _cap
        return _orig_req(value, low, high, name)

    _core.require_number = _req
    import mission.v5_robot_guard as _g  # noqa: E402
    if getattr(_g, "require_number", None) is _orig_req:
        _g.require_number = _req
    print("C05_OURS_GUARD speed cap relaxed to %.2f m/s (team limit 0.22)" % _cap, flush=True)

from mission.v5_robot_guard import main  # noqa: E402

print("C05_OURS_GUARD profile", a.profile, flush=True)
main(["--profile", a.profile])
