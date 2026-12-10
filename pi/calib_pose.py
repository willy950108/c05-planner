#!/usr/bin/env python3
"""Camera-bias fit at ANY ruler-placed pose (the planner service only uses the start pose).
usage: calib_pose.py X_cm Y_cm HEADING_deg [seconds] [tag]
Collects line points for N s, fits (dx, dy, dyaw) with the planner's own fit_bias,
saves calib_lines/pose_<tag>.json. Robot must stand still."""
import json, math, sys, time, os
import numpy as np
import rclpy
from sensor_msgs.msg import Image
from c05_planner.line_detect import GroundCamera, detect_line_points, fit_bias
from c05_planner.field import Field

x, y, hd = float(sys.argv[1]) / 100, float(sys.argv[2]) / 100, float(sys.argv[3])
secs = float(sys.argv[4]) if len(sys.argv) > 4 else 3.0
tag = sys.argv[5] if len(sys.argv) > 5 else time.strftime("%H%M%S")
FF = "/root/ros2_ws/c05_ours/field_ours.json"
field = Field.from_json(FF) if os.path.exists(FF) else Field()
rclpy.init(); n = rclpy.create_node("c05_ours_calib_pose")
st = {"depth": None, "frames": [], "cam": None}


def on_depth(m):
    if m.encoding in ("16UC1", "mono16"):
        st["depth"] = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width) * 0.001


def on_color(m):
    if st["cam"] is None: st["cam"] = GroundCamera(w=m.width, h=m.height)
    img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[..., :3]
    if m.encoding.lower().startswith("rgb"): img = img[..., ::-1]
    d = st["depth"] if (st["depth"] is not None and st["depth"].shape[:2] == img.shape[:2]) else None
    st["frames"].append(detect_line_points(np.ascontiguousarray(img), st["cam"], depth_m=d))


n.create_subscription(Image, "/camera/camera/aligned_depth_to_color/image_raw", on_depth, 5)
n.create_subscription(Image, "/camera/camera/color/image_raw", on_color, 5)
end = time.time() + secs
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
fr = st["frames"]
pts = [len(p) for p in fr]
bias, res = fit_bias(fr, (x, y, math.radians(hd)), field)
out = {"pose_cm_deg": [x * 100, y * 100, hd], "bias": bias, "residual_m": res, "frames": len(fr),
       "points_per_frame": round(sum(pts) / max(1, len(pts)), 1)}
os.makedirs("/root/ros2_ws/c05_ours/calib_lines", exist_ok=True)
json.dump(out, open("/root/ros2_ws/c05_ours/calib_lines/pose_%s.json" % tag, "w"))
print("pose (%.0f,%.0f,%.0f) frames %d pts/frame %.0f -> dx %+.1f cm dy %+.1f cm dyaw %+.2f deg residual %s" % (
    x * 100, y * 100, hd, len(fr), out["points_per_frame"], bias[0] * 100, bias[1] * 100, math.degrees(bias[2]),
    "%.1f cm" % (res * 100) if res is not None else "n/a"))
