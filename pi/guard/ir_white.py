#!/usr/bin/env python3
"""Publish an always-white IR reading [0,0,0,0] at 100 Hz on /c05_ours/ir_white (for run_guard.py --no-ir)."""
import rclpy
from std_msgs.msg import UInt8MultiArray

rclpy.init()
n = rclpy.create_node("c05_ours_ir_white")
pub = n.create_publisher(UInt8MultiArray, "/c05_ours/ir_white", 10)
n.create_timer(0.01, lambda: pub.publish(UInt8MultiArray(data=[0, 0, 0, 0])))
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
