#!/usr/bin/env python3
"""Pivot-in-place test through the Guard: for each rate, turn ~DUR s, stop, measure.
Alternates direction so the robot ends roughly where it started. Prints commanded vs achieved
yaw rate (odom), ramp-up time, and overshoot after stop."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

RATES = [float(x) for x in (sys.argv[1] if len(sys.argv) > 1 else "0.5,1.0,1.5").split(",")]
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
rclpy.init()
n = rclpy.create_node("c05_ours_turn_test")
pub = n.create_publisher(TwistStamped, "/c05/v5/cmd_vel", 10)
od = []


def cb(m):
    q = m.pose.pose.orientation
    od.append((time.monotonic(), math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
               m.twist.twist.angular.z))


n.create_subscription(Odometry, "/odom", cb, 50)


def send(w, secs):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        msg = TwistStamped()
        msg.header.stamp = n.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.angular.z = w
        pub.publish(msg)
        rclpy.spin_once(n, timeout_sec=0.05)


def unwrap(a):
    out = [a[0]]
    for x in a[1:]:
        d = math.atan2(math.sin(x - out[-1]), math.cos(x - out[-1]))
        out.append(out[-1] + d)
    return out


send(0.0, 1.0)
sign = 1
for w in RATES:
    w = sign * w
    t_start = time.monotonic()
    send(w, DUR)
    t_stop = time.monotonic()
    send(0.0, 1.5)
    seg = [x for x in od if t_start - 0.1 <= x[0] <= t_stop + 1.5]
    yaw = unwrap([x[1] for x in seg])
    ts = [x[0] for x in seg]
    rates = [x[2] for x in seg if t_start + 0.8 <= x[0] <= t_stop]
    ss = sum(rates) / len(rates) if rates else float("nan")
    ramp = next((x[0] - t_start for x in seg if abs(x[2]) >= 0.9 * abs(w)), float("nan"))
    i_stop = min(range(len(ts)), key=lambda i: abs(ts[i] - t_stop))
    turned_cmd = yaw[i_stop] - yaw[0]
    overshoot = yaw[-1] - yaw[i_stop]
    print("cmd %+.2f rad/s | steady %+.2f (%.0f%%) | ramp-to-90%% %.2f s | turned %.0f deg in %.1f s | coast after stop %+.1f deg"
          % (w, ss, 100 * ss / w, ramp, math.degrees(turned_cmd), DUR, math.degrees(overshoot)), flush=True)
    sign = -sign
send(0.0, 0.5)
