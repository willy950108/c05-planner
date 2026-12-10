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
    print("C05_OURS_GUARD IR ignored (listening to /c05_ours/ir_white)", flush=True)

from mission.v5_robot_guard import main  # noqa: E402

print("C05_OURS_GUARD profile", a.profile, flush=True)
main(["--profile", a.profile])
