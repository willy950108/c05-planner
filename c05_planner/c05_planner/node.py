"""ROS2 wrapper. All topic names are parameters so it can be wired to the
team's existing pipeline without touching their nodes.

ASSUMED interfaces (to be confirmed against the team's code):
  pose      nav_msgs/Odometry   (field frame if pose_in_field, else odom frame
                                 whose origin is the start pose)
  detections std_msgs/String    JSON list [{"color":"blue|red|yellow|green|fallen",
                                 "x":m,"y":m}] in field frame (or base frame, see
                                 detections_frame)
  cmd_vel   geometry_msgs/Twist
  start     std_msgs/Empty      (start button -> motion begins)
  restart   std_msgs/String     "left" | "right" [+ ",reset"] (second attempt)
  status    std_msgs/String     JSON scoreboard, 5 Hz
"""
import json
import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, String

from .field import Field
from .mission import Mission


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class C05Planner(Node):
    def __init__(self):
        super().__init__("c05_planner")
        p = self.declare_parameter
        p("mode", "auto")                       # auto | explore | prior
        p("prior_file", "~/c05/bottles_prior.json")
        p("start", "left")                      # left | right
        p("field_file", "")
        p("run_time", 60.0)
        p("v_max", 0.21)
        p("w_max", 2.0)
        p("pose_topic", "/odom")
        p("pose_in_field", False)
        p("detections_topic", "/c05/detections")
        p("detections_frame", "field")          # field | base
        p("cmd_vel_topic", "/cmd_vel")
        p("start_topic", "/c05/start")
        p("restart_topic", "/c05/restart")
        p("status_topic", "/c05/status")
        g = lambda n: self.get_parameter(n).value
        import os
        field = Field.from_json(g("field_file")) if g("field_file") else Field()
        self.m = Mission(field=field, start=g("start"),
                         prior_file=os.path.expanduser(g("prior_file")),
                         mode=g("mode"), run_time=g("run_time"),
                         v_max=g("v_max"), w_max=g("w_max"),
                         log=lambda s: self.get_logger().info(s))
        self.pose_in_field = g("pose_in_field")
        self.det_frame = g("detections_frame")
        self.lock = threading.Lock()
        self.odom = None
        self.odom_origin = None      # odom pose at start/restart
        self.dets = []
        self.cmd_pub = self.create_publisher(Twist, g("cmd_vel_topic"), 10)
        self.status_pub = self.create_publisher(String, g("status_topic"), 10)
        self.create_subscription(Odometry, g("pose_topic"), self.on_pose, 20)
        self.create_subscription(String, g("detections_topic"), self.on_dets, 10)
        self.create_subscription(Empty, g("start_topic"), self.on_start, 1)
        self.create_subscription(String, g("restart_topic"), self.on_restart, 1)
        # bring-up phase: read the photo file and pre-compute the route NOW,
        # so pressing start costs no time.
        self.m.prestart()
        self.create_timer(0.05, self.tick)
        self.create_timer(0.2, self.pub_status)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        p = msg.pose.pose
        with self.lock:
            self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def field_pose(self):
        if self.odom is None:
            return None
        if self.pose_in_field:
            return self.odom
        sx, sy, syaw = self.m.start_pose
        if self.odom_origin is None:
            self.odom_origin = self.odom
        ox, oy, oyaw = self.odom_origin
        dx, dy = self.odom[0] - ox, self.odom[1] - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        lx, ly = c * dx - s * dy, s * dx + c * dy           # in start frame
        c, s = math.cos(syaw), math.sin(syaw)
        return (sx + c * lx - s * ly, sy + s * lx + c * ly, syaw + (self.odom[2] - oyaw))

    def on_dets(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.dets.extend(d if isinstance(d, list) else d.get("detections", []))

    def on_start(self, _):
        with self.lock:
            if self.m.state == "armed":
                self.odom_origin = self.odom
                self.m.run_start(self.now())

    def on_restart(self, msg):
        parts = [x.strip() for x in msg.data.split(",")]
        start = parts[0] if parts and parts[0] in ("left", "right") else None
        with self.lock:
            self.odom_origin = self.odom          # robot was put back in the zone
            self.m.restart(self.now(), start=start, bottles_reset="reset" in parts)

    def tick(self):
        tw = Twist()
        with self.lock:
            pose = self.field_pose()
            dets, self.dets = self.dets, []
            if self.m.state == "running" and pose is not None:
                if self.det_frame == "base":
                    c, s = math.cos(pose[2]), math.sin(pose[2])
                    dets = [dict(d, x=pose[0] + c * d["x"] - s * d["y"],
                                 y=pose[1] + s * d["x"] + c * d["y"]) for d in dets]
                v, w = self.m.step(self.now(), pose, dets)
                tw.linear.x, tw.angular.z = float(v), float(w)
        # before the whistle and after the end this is always zero
        self.cmd_pub.publish(tw)

    def pub_status(self):
        with self.lock:
            st = self.m.status(self.now())
        self.status_pub.publish(String(data=json.dumps(st, ensure_ascii=False)))


def main():
    rclpy.init()
    n = C05Planner()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(n)
    try:
        ex.spin()
    finally:
        n.cmd_pub.publish(Twist())
        n.destroy_node()
        rclpy.shutdown()
