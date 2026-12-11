"""ROS2 wrapper wired to the team's existing robot stack (see
robot-code-analysis.md, 2026-12-09). Runs INSTEAD of their c05_motion node;
camera, YOLO vision, IR node, Guard and the TurtleBot base stay as they are.

  in   /odom                    nav_msgs/Odometry  (anchored to the start pose)
  in   /c05/observations        std_msgs/String  [stamp, [[color, fwd_m, left_m], ...]]
                                (relative to the wheel axle, +x forward, +y left)
  in   /c05/v5/guard            std_msgs/String  Guard status (watch boundary_latched)
  out  /c05/v5/cmd_vel          geometry_msgs/TwistStamped (base_link, fresh stamp,
                                0 <= v <= v_max, |w| <= w_max) -> Guard -> /cmd_vel
  out  /c05/v5/yellow_passage   std_msgs/String  [t, zone]  before driving into a diamond
  out  /c05/planner_status      std_msgs/String  JSON scoreboard, route, bottles (5 Hz)
  srv  /c05/start, /c05/stop    std_srvs/Trigger
  in   /c05/restart             std_msgs/String  "" (= other start zone) | "left" | "right" [",reset"]
Never publishes /cmd_vel itself (only the Guard may).
"""
import bisect
import json
import math
import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String, UInt8MultiArray
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from .field import Field
from .mission import Mission


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class C05Planner(Node):
    def __init__(self):
        super().__init__("c05_planner")
        p = self.declare_parameter
        p("mode", "auto")                       # auto | explore | prior | practice (soft prior, comma-separated files ok)
        p("prior_file", "~/c05/bottles_prior.json")
        p("speed_preset", "")                   # v0.3.14-speed: "" normal | cruise | fast | fast_cruise (overrides v_max/w_max/cruise_v)
        p("cruise_v", 0.0)                      # v0.3.14-speed: >v_max = faster on long clear straights (0 = off)
        p("cruise_clear", 0.10)                 # m of line slack (plus pose uncertainty) needed to cruise
        p("cruise_slow", 0.40)                  # m: back at v_max this far before a bend / the target
        p("photo_correct", True)                # v0.3.12: undo the wide-angle photo stretch
        p("photo_corr_x", "0.065,0.957")        # x' = a + b*x (tools/fit_photo_corr.py)
        p("photo_corr_y", "0.0049,0.930")       # y' = a + b*y
        p("photo_yellow_at", "1.80,0.18;1.80,1.82")  # true yellow spots (diamond centres)
        p("photo_yellow_snap", 0.25)            # m; 0 = no snap
        p("prior_clamp", 0.15)                  # m; photo bottles this far outside are pulled in (0 = drop as before)
        p("start", "left")                      # left | right
        p("field_file", "")                     # ours or the team's c05/field.json
        p("run_time", 60.0)
        p("v_max", 0.18)                        # Guard speed cap
        p("w_max", 0.42)                        # Guard pivot cap (rad/s)
        p("forward_only", True)                 # Guard rejects linear.x < 0
        p("ir_safe", True)                      # Guard latches on any inner-line IR hit
        p("camera_x", 0.027)                    # camera_mount_m_deg x
        p("plan_speed", 0.15)                   # route time estimate: measured mean travel speed
        p("plan_slack", 0.10)                   # keep 10% of the remaining time free
        p("watchdog_s", 4.0)                    # no 5 cm of travel for this long -> forced escape
        p("near_line_hits", True)               # v0.3: relaxed last 35 cm to bottles next to lines
        p("reverse_turns", True)                # v0.3: back up 10 cm when no room to turn (needs forward_only false)
        p("zone_retrace", True)                 # v0.3: back out of obstacle zones on the entry path (needs forward_only false)
        p("layout_memory", True)                # v0.3: several practice layouts "a.json;b.json" in mode practice
        p("start_placement", "ruler")           # v0.3.1: ruler | hand (hand: camera lines fix the start pose before the button)
        p("target_lock", True)                  # v0.3.2 A: keep the target until hit/gone (switch: +30%, not within 1.5 s)
        p("strict_missing", True)               # v0.3.2 B: missing = 1.5 s continuously in view and unseen
        p("no_spin", True)                      # v0.3.2 B: no route -> nearest bottle instead of spinning
        p("opportunistic", True)                # v0.3.2 C: any bottle in the plow counts
        p("corner_approach", False)             # v0.3.2 D: straight 40 cm final run at bottles near lines (off: cost score in sim)
        p("corner_giveup", 3.0)                 # v0.3.2 D: s within 30 cm of a target without a hit (0 = off)
        p("endgame_s", 15.0)                    # v0.3.2 E: last s without trips > 1.5 m (0 = off)
        p("line_max_yaw_deg", 20.0)             # v0.3.2: total camera heading fix allowed (was 8)
        p("field_clamp", True)                  # v0.3.3: pull detections just outside the field in, drop far-out ones
        p("confirm_fallen", True)               # v0.3.3: timed-out hits stay unconfirmed (no red bonus until seen down)
        p("revisit_unconfirmed", False)         # v0.3.3: go back for unconfirmed bottles (sim: costs points)
        p("collateral", True)                   # v0.3.3: lost right after we brushed it = knocked (unconfirmed), not missing
        p("no_rehit", True)                     # v0.3.4: hit but still standing -> another target
        p("armed_route", False)                 # v0.3.4: re-plan while armed from the camera, leave at once
        p("on_the_way", 0.0)                    # v0.3.4: extra seconds allowed to take a bottle next to the route (0 = off)
        p("red_hunt", 5.0)                      # v0.3.4: 5 reds down, 6th never seen -> unseen ground worth this (0 = off)
        p("lap_right_up", False)                # v0.3.4: right start explores up the right side first
        p("time_cap", True)                     # v0.3.5: give a bottle up for good after blue 5 / red 7 / yellow,green 9 s within 0.45 m
        p("soft_margin", 0.0)                   # v0.3.7: >0 (e.g. 0.12 m): legs keep off the lines (fewer Guard brakes)
        p("nudge", False)                       # v0.3.7: bend the path to hit a bottle 8-20 cm beside it
        p("drop_policy", "route")               # v0.3.9: target dropped -> nearest | route (next planned stop) | best; v0.3.10 default route (group B)
        p("giveup_final", True)                 # v0.3.9: a bottle given up (3 s close, no hit) is not chased again
        p("glance_after_s", 5.0)                # v0.3.9: no glance in the first N s (e.g. 5)
        p("circle_ortho", True)                 # v0.3.9: circle limited only by the orthographic rule (no 50 cm skip)
        p("plow_reach", True)                   # v0.3.10: line-side final run only until the plow reaches the bottle
        p("line_max_total", 0.45)               # v0.3.10: camera line correction total limit at the robot (was 0.25 m)
        p("confirm_down", False)                # v0.3.10: down only if seen lying / 1.5 s unseen in view; guesses not scored
        p("slip_detect", False)                 # v0.3.10: wheels slip (bottle under plow) -> wiggle + drop target
        p("plow_front", 0.11)                   # v0.3.10: robot centre -> plow face (m); set after the longer plow
        p("plow_half", 0.09)                    # v0.3.10: half width of the plow hit band (m)
        p("relative_charge", True)              # v0.3.11: edge bottles: last leg from the camera's relative bearing/range
        p("edge_cap", 5.0)                      # v0.3.11: time cap (s) for line-side / zone bottles (0 = normal caps)
        p("reassoc_missing", True)              # v0.3.3: re-sighting near a missing/hit track = same bottle
        p("cap_merge", True)                    # v0.3.3: colour over its rule count -> merge/drop weakest track
        p("far_range", 0.0)                     # v0.3.3: >0: detections 1.3..far_range m may start tracks
        p("glance", True)                       # v0.3.3: look 30-40 deg sideways at unseen ground (~1 s)
        p("glance_deg", 40.0)
        p("glance_min_cells", 20)               # unseen 10x10 cm cells needed to glance
        p("glance_gap", 6.0)                    # s between glances
        p("scan_mid", True)                     # v0.3.3: one wider look at (1.8,0.4) and (1.8,1.6)
        p("manual_layout", True)                # v0.3.1: choose layout A/B/C by hand before start (button / UDP "layout next")
        p("planner_params", "{}")               # JSON, e.g. {"yellow_bonus": 8, "explore_discount": 0.6}
        p("run_log_dir", "~/c05/runs")          # one JSON record per attempt
        p("pose_topic", "/odom")
        p("observations_topic", "/c05/observations")
        p("cmd_topic", "/c05/v5/cmd_vel")
        p("cmd_stamped", True)
        p("guard_topic", "/c05/v5/guard")
        p("yellow_topic", "/c05/v5/yellow_passage")
        p("status_topic", "/c05/planner_status")
        p("start_service", "/c05/start")
        p("stop_service", "/c05/stop")
        p("restart_topic", "/c05/restart")
        p("layout_topic", "/c05/layout")         # String: A | B | C | next | auto (before start)
        p("ir_topic", "/c05/ir_sensors")        # [FL, FR, RL, RR], 1 = black
        p("ir_correct", True)                   # use IR line hits to correct the pose
        p("udp_port", 47805)                    # local control for the GPIO button (0 = off)
        p("line_correct", True)                 # camera black-line localisation
        p("color_topic", "/camera/camera/color/image_raw")
        p("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        p("line_rate", 5.0)
        p("line_calib_file", "~/c05/line_calib.json")
        g = lambda n: self.get_parameter(n).value
        kw = {"ir_safe": g("ir_safe")}
        field = Field.from_json(g("field_file"), **kw) if g("field_file") else Field(**kw)
        self.v_max, self.w_max = g("v_max"), g("w_max")
        self.forward_only = g("forward_only")
        from .photo_corr import parse_pair, parse_points, DEFAULT_X, DEFAULT_Y
        field.photo_corr = {"on": g("photo_correct"), "x": parse_pair(g("photo_corr_x"), DEFAULT_X),
                            "y": parse_pair(g("photo_corr_y"), DEFAULT_Y),
                            "yellow_at": parse_points(g("photo_yellow_at")),
                            "yellow_snap_r": g("photo_yellow_snap"), "clamp": g("prior_clamp")}
        self.m = Mission(field=field, start=g("start"),
                         prior_file=",".join(os.path.expanduser(q.strip()) for q in g("prior_file").split(",")),
                         mode=g("mode"), run_time=g("run_time"),
                         v_max=self.v_max, w_max=self.w_max, cruise_v=g("cruise_v"), cruise_clear=g("cruise_clear"), cruise_slow=g("cruise_slow"), speed_preset=g("speed_preset"),
                         forward_only=self.forward_only, cam_offset=g("camera_x"),
                         plan_speed=g("plan_speed"), plan_slack=g("plan_slack"), wd_time=g("watchdog_s"),
                         near_line_hits=g("near_line_hits"), reverse_turns=g("reverse_turns"),
                         zone_retrace=g("zone_retrace"), layout_memory=g("layout_memory"),
                         manual_layout=g("manual_layout"), start_placement=g("start_placement"),
                         target_lock=g("target_lock"), no_spin=g("no_spin"), opportunistic=g("opportunistic"),
                         corner_approach=g("corner_approach"), corner_giveup=g("corner_giveup"),
                         endgame_s=g("endgame_s"), line_max_yaw_deg=g("line_max_yaw_deg"),
                         field_clamp=g("field_clamp"), reassoc_missing=g("reassoc_missing"), confirm_fallen=g("confirm_fallen"), revisit_unconfirmed=g("revisit_unconfirmed"), collateral=g("collateral"), no_rehit=g("no_rehit"), armed_route=g("armed_route"), on_the_way=g("on_the_way"), red_hunt=g("red_hunt"), lap_right_up=g("lap_right_up"), time_cap=g("time_cap"), soft_margin=g("soft_margin"), nudge=g("nudge"), drop_policy=g("drop_policy"), giveup_final=g("giveup_final"), glance_after_s=g("glance_after_s"), circle_ortho=g("circle_ortho"), plow_reach=g("plow_reach"), line_max_total=g("line_max_total"), confirm_down=g("confirm_down"), slip_detect=g("slip_detect"), plow_front=g("plow_front"), plow_half=g("plow_half"), relative_charge=g("relative_charge"), edge_cap=g("edge_cap"), cap_merge=g("cap_merge"), far_range=g("far_range"),
                         glance=g("glance"), glance_deg=g("glance_deg"), glance_min_cells=g("glance_min_cells"),
                         glance_gap=g("glance_gap"), scan_mid=g("scan_mid"),
                         log=lambda s: self.get_logger().info(s))
        try:
            for k, val in json.loads(g("planner_params") or "{}").items():
                tgt = self.m.pl if hasattr(self.m.pl, k) else (self.m if hasattr(self.m, k) else None)
                if tgt is None:
                    self.get_logger().warn("planner_params: unknown %s" % k)
                else:
                    setattr(tgt, k, val)
        except ValueError as e:
            self.get_logger().error("planner_params not JSON: %r" % (e,))
        self.m.sb.strict_missing = g("strict_missing")
        # v0.3.14-speed: the node's own clamp must allow the preset / cruise speed
        self.v_max, self.w_max = max(self.m.v_max, self.m.cruise_v), self.m.w_max
        self.get_logger().info("speed: preset %s v_max %.2f w_max %.2f cruise %.2f" % (
            self.m.speed_preset, self.m.v_max, self.m.w_max, self.m.cruise_v))
        self.run_log_dir = os.path.expanduser(g("run_log_dir"))
        self._prev_state = None
        self.lock = threading.Lock()
        self.odom = None
        self.odom_origin = None
        self.hist_t, self.hist_p = [], []       # field-pose history for image-time lookup
        self.dets = []
        self.guard = {}
        self.yellow_sent = {}
        self.stamped = g("cmd_stamped")
        self.cmd_pub = self.create_publisher(TwistStamped if self.stamped else Twist, g("cmd_topic"), 10)
        self.status_pub = self.create_publisher(String, g("status_topic"), 10)
        self.yellow_pub = self.create_publisher(String, g("yellow_topic"), 10)
        # separate callback groups: images / inputs / control must not wait
        # for each other (v0.2.1 ran everything in one group -> 2 Hz commands)
        self.g_ctrl = MutuallyExclusiveCallbackGroup()
        self.g_in = MutuallyExclusiveCallbackGroup()
        self.g_img = MutuallyExclusiveCallbackGroup()
        self.g_misc = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Odometry, g("pose_topic"), self.on_odom, 50, callback_group=self.g_in)
        self.create_subscription(String, g("observations_topic"), self.on_obs, 10, callback_group=self.g_in)
        self.create_subscription(String, g("guard_topic"), self.on_guard, 10, callback_group=self.g_misc)
        self.create_subscription(String, g("restart_topic"), self.on_restart, 1, callback_group=self.g_misc)
        self.create_subscription(String, g("layout_topic"), self.on_layout, 1, callback_group=self.g_misc)
        self.ir_correct = g("ir_correct")
        self.create_subscription(UInt8MultiArray, g("ir_topic"), self.on_ir, 50, callback_group=self.g_in)
        self.create_service(Trigger, g("start_service"), self.srv_start, callback_group=self.g_misc)
        self.create_service(Trigger, g("stop_service"), self.srv_stop, callback_group=self.g_misc)
        # bring-up: read the photo file and pre-compute the route before the start
        self.m.prestart()
        self.m.async_plan = True
        self.cmd = (0.0, 0.0)
        self.cmd_t = 0.0
        self.tick_dt = []
        self.create_timer(0.05, self.tick, callback_group=self.g_ctrl)
        self.create_timer(0.05, self.publish_cmd, callback_group=self.g_misc)
        self.create_timer(0.2, self.pub_status, callback_group=self.g_misc)
        threading.Thread(target=self.plan_loop, daemon=True).start()
        # camera line correction
        self.line_on = g("line_correct")
        self.calib_file = os.path.expanduser(g("line_calib_file"))
        self.bias = (0.0, 0.0, 0.0)
        try:
            self.bias = tuple(json.load(open(self.calib_file))["bias"])
            self.get_logger().info("line calibration loaded: %s" % (self.bias,))
        except (OSError, ValueError, KeyError):
            self.get_logger().warn("no line calibration file (%s): camera line correction OFF "
                                   "(run /c05/calibrate_lines first)" % self.calib_file)
            self.line_on = False
        self.gcam = None
        self.depth = None
        self.last_line = 0.0
        self.line_period = 1.0 / max(0.5, g("line_rate"))
        self.calib_frames = None
        self.create_subscription(Image, g("color_topic"), self.on_color, 1, callback_group=self.g_img)
        self.create_subscription(Image, g("depth_topic"), self.on_depth, 1, callback_group=self.g_img)
        self.create_service(Trigger, "/c05/calibrate_lines", self.srv_calib, callback_group=self.g_misc)
        if g("udp_port"):
            threading.Thread(target=self.udp_loop, args=(g("udp_port"),), daemon=True).start()

    def udp_loop(self, port):
        """Tiny local control channel so a GPIO button script on the host can
        start/restart/stop without the slow ros2 CLI. Only binds 127.0.0.1."""
        import socket
        sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sk.bind(("127.0.0.1", port))
        while rclpy.ok():
            data, addr = sk.recvfrom(256)
            cmd = data.decode(errors="ignore").strip().split()
            reply = {}
            if cmd and cmd[0] == "start":
                r = self.srv_start(None, Trigger.Response())
                reply = {"ok": r.success, "msg": r.message}
            elif cmd and cmd[0] == "calibrate":
                r = self.srv_calib(None, Trigger.Response())
                reply = {"ok": r.success, "msg": r.message}
            elif cmd and cmd[0] == "restart":
                self.on_restart(String(data=",".join(cmd[1:]) or ""))
                reply = {"ok": True}
            elif cmd and cmd[0] == "layout":
                with self.lock:
                    reply = {"layout": self.m.select_layout(cmd[1] if len(cmd) > 1 else "")}
            elif cmd and cmd[0] == "placement" and len(cmd) > 1 and cmd[1] in ("hand", "ruler"):
                with self.lock:
                    if self.m.state in ("init", "armed"):
                        self.m.start_placement = cmd[1]
                    reply = {"placement": self.m.start_placement}
            elif cmd and cmd[0] == "stop":
                self.srv_stop(None, Trigger.Response())
                reply = {"ok": True}
            with self.lock:
                lm = self.m.layouts
                reply.setdefault("layout", None if lm is None else
                                 ("auto" if getattr(lm, "manual", None) is None else lm.names[lm.manual]))
                reply.update({"state": self.m.state, "mode": self.m.mode,
                              "layouts": 0 if lm is None else len(lm.layouts),
                              "score": self.m.sb.attempt_score(),
                              "odom": self.odom is not None})
            sk.sendto(json.dumps(reply).encode(), addr)

    def on_depth(self, msg):
        import numpy as np
        if msg.encoding in ("16UC1", "mono16"):
            self.depth = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width) * 0.001

    def on_color(self, msg):
        if not (self.line_on or self.calib_frames is not None):
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t - self.last_line < self.line_period:
            return
        self.last_line = t
        import numpy as np
        from .line_detect import GroundCamera, detect_line_points, apply_bias
        if self.gcam is None:
            self.gcam = GroundCamera(w=msg.width, h=msg.height)
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[..., :3]
        if msg.encoding.lower().startswith("rgb"):
            img = img[..., ::-1]
        d = self.depth if (self.depth is not None and self.depth.shape[:2] == img.shape[:2]) else None
        P = detect_line_points(np.ascontiguousarray(img), self.gcam, depth_m=d)
        if self.calib_frames is not None:
            self.calib_frames.append(P)
            return
        P = apply_bias(P, self.bias)
        with self.lock:
            pose = self.pose_at(t)
            running = self.m.state == "running" or (
                self.m.state == "armed" and self.m.start_placement == "hand")
        if running and pose is not None and len(P):
            # raw odometry pose at image time; the update itself is cheap to
            # apply and runs outside the control lock
            self.m.line_update([tuple(p) for p in P], pose)

    def srv_calib(self, req, resp):
        """Robot standing still at the precisely placed start pose: collect
        ~3 s of frames and fit the camera-mount bias, save it."""
        import time
        from .line_detect import fit_bias
        if self.m.state != "armed":
            resp.success, resp.message = False, "only while armed (before start)"
            return resp
        self.calib_frames = []
        time.sleep(3.0)
        frames, self.calib_frames = self.calib_frames, None
        bias, res = fit_bias(frames, self.m.start_pose, self.m.f)
        if res is None:
            resp.success, resp.message = False, "no lines seen"
            return resp
        self.bias = bias
        os.makedirs(os.path.dirname(self.calib_file), exist_ok=True)
        json.dump({"bias": bias, "residual_m": res, "start": self.m.start_name,
                   "frames": len(frames)}, open(self.calib_file, "w"))
        resp.success = True
        resp.message = "bias dx=%.3f dy=%.3f dyaw=%.2fdeg residual %.1f cm (saved)" % (
            bias[0], bias[1], math.degrees(bias[2]), res * 100)
        return resp

    def on_ir(self, msg):
        if not self.ir_correct:
            return
        with self.lock:
            if self.m.state == "running" and self.odom is not None:
                raw = self.field_pose()
                self.m.ir_update([b == 1 for b in msg.data[:4]], raw)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------- pose ----------------
    def on_odom(self, msg):
        p = msg.pose.pose
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))
            if self.odom_origin is None:
                self.odom_origin = self.odom
            fp = self.field_pose()
            self.hist_t.append(t)
            self.hist_p.append(fp)
            if len(self.hist_t) > 400:
                del self.hist_t[:100], self.hist_p[:100]

    def field_pose(self):
        if self.odom is None or self.odom_origin is None:
            return None
        sx, sy, syaw = self.m.start_pose
        ox, oy, oyaw = self.odom_origin
        dx, dy = self.odom[0] - ox, self.odom[1] - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        lx, ly = c * dx - s * dy, s * dx + c * dy
        c, s = math.cos(syaw), math.sin(syaw)
        return (sx + c * lx - s * ly, sy + s * lx + c * ly, wrap(syaw + self.odom[2] - oyaw))

    def pose_at(self, t):
        if not self.hist_t:
            return None
        i = bisect.bisect_left(self.hist_t, t)
        if i <= 0:
            return self.hist_p[0]
        if i >= len(self.hist_t):
            return self.hist_p[-1]
        t0, t1 = self.hist_t[i - 1], self.hist_t[i]
        a = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        p0, p1 = self.hist_p[i - 1], self.hist_p[i]
        return (p0[0] + a * (p1[0] - p0[0]), p0[1] + a * (p1[1] - p0[1]),
                p0[2] + a * wrap(p1[2] - p0[2]))

    # ---------------- inputs ----------------
    def on_obs(self, msg):
        try:
            stamp, items = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        with self.lock:
            pose = self.pose_at(float(stamp))
            if pose is None:
                return
            pose = self.m.corrected(pose)          # include the line correction
            c, s = math.cos(pose[2]), math.sin(pose[2])
            for it in items:
                color, fwd, left = str(it[0]).lower(), float(it[1]), float(it[2])
                color = {"fallen_bottle": "fallen"}.get(color, color.split("_")[0])
                if color not in ("blue", "red", "yellow", "green", "fallen"):
                    continue
                self.dets.append({"color": color, "x": pose[0] + c * fwd - s * left,
                                  "y": pose[1] + s * fwd + c * left})

    def on_guard(self, msg):
        try:
            self.guard = json.loads(msg.data)
        except ValueError:
            return
        if self.guard.get("boundary_latched") and self.m.state == "running":
            self.get_logger().error("Guard latched (IR on a line) -> run over; use /c05/restart")

    def srv_start(self, req, resp):
        with self.lock:
            if self.m.state != "armed":
                resp.success, resp.message = False, "state is %s" % self.m.state
                return resp
            self.odom_origin = self.odom
            self.hist_t, self.hist_p = [], []
            self.m.run_start(self.now())
        resp.success, resp.message = True, "running, mode %s" % self.m.mode
        return resp

    def srv_stop(self, req, resp):
        with self.lock:
            self.m.state = "stopped"
        resp.success, resp.message = True, "stopped"
        return resp

    def on_layout(self, msg):
        with self.lock:
            cur = self.m.select_layout(msg.data)
        self.get_logger().info("layout choice: %s" % cur)

    def on_restart(self, msg):
        parts = [x.strip() for x in msg.data.split(",")]
        start = parts[0] if parts and parts[0] in ("left", "right") else None
        with self.lock:
            if self.m.state not in ("running", "done", "stopped") or self.m.t0 is None:
                self.get_logger().warn("restart ignored: no run has started yet")
                return
            if self.m.state == "running":
                self.save_run("restart")          # keep attempt 1 before it is reset
            self.odom_origin = self.odom      # robot was put back in the start zone
            self.hist_t, self.hist_p = [], []
            self.m.restart(self.now(), start=start, bottles_reset="reset" in parts)

    # ---------------- control ----------------
    def tick(self):
        t0 = time.time()
        v = w = 0.0
        with self.lock:
            pose = self.field_pose()
            dets, self.dets = self.dets, []
            if self.m.state == "armed" and pose is not None and dets:
                self.m.observe_armed(self.now(), pose, dets)
            if self.m.state == "running" and pose is not None:
                v, w = self.m.step(self.now(), pose, dets)
                try:
                    self.announce_yellow(self.m.corrected(pose))
                except Exception as e:
                    self.get_logger().warn("announce_yellow: %r" % (e,))
        st = self.m.state
        if self._prev_state == "running" and st != "running":
            self.save_run("end")
        self._prev_state = st
        if self.forward_only:
            v = max(0.0, v)
        self.cmd = (min(self.v_max, v), max(-self.w_max, min(self.w_max, w)))
        self.cmd_t = time.time()
        self.tick_dt.append(time.time() - t0)
        self.tick_dt = self.tick_dt[-100:]

    def save_run(self, why):
        """Write the run record (trace, events, log, params) for review."""
        try:
            os.makedirs(self.run_log_dir, exist_ok=True)
            rec = self.m.run_record()
            rec["saved_because"] = why
            fn = os.path.join(self.run_log_dir, time.strftime("run_%Y%m%d_%H%M%S") +
                              "_a%d.json" % rec.get("attempt", 1))
            with open(fn, "w") as f:
                json.dump(rec, f, default=str)
            self.get_logger().info("run record saved: %s" % fn)
        except Exception as e:
            self.get_logger().error("save_run: %r" % (e,))

    def publish_cmd(self):
        """Always 20 Hz with a fresh stamp (Guard drops anything older than
        0.25 s). If the control tick has not produced a command for 0.3 s the
        command is zero."""
        v, w = self.cmd
        if time.time() - self.cmd_t > 0.3 or self.m.state != "running":
            v = w = 0.0
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        else:
            msg = Twist()
            msg.linear.x, msg.angular.z = float(v), float(w)
        self.cmd_pub.publish(msg)

    def plan_loop(self):
        while rclpy.ok():
            try:
                busy = self.m.plan_worker(self.lock)
            except Exception as e:   # keep the planner thread alive no matter what
                self.get_logger().error("plan_worker: %r" % (e,))
                busy = False
            if not busy:
                time.sleep(0.02)

    def announce_yellow(self, pose):
        """Tell the Guard we are about to cross a diamond outline on purpose.
        ASSUMPTION: same [t, zone] message c05_motion sends; zone 0 = bottom
        diamond, 1 = top. Verify against the scoped Guard before Saturday."""
        t = self.m.target
        if t is None or t.kind != "bottle" or t.color != "yellow":
            return
        for zone, (dx, dy) in enumerate(sorted(self.m.f.diamonds, key=lambda d: d[1])):
            if math.hypot(dx - pose[0], dy - pose[1]) < 0.45 and \
                    self.now() - self.yellow_sent.get(zone, -9) > 1.0:
                self.yellow_sent[zone] = self.now()
                self.yellow_pub.publish(String(data=json.dumps([self.now(), zone])))

    def pub_status(self):
        with self.lock:
            st = self.m.status(self.now())
            st["guard_latched"] = bool(self.guard.get("boundary_latched"))
            fp = self.field_pose()
            st["odom_pose"] = None if fp is None else [round(v, 3) for v in fp]
            # live planner pose = odometry + correction, same instant as odom_pose
            st["pose"] = None if fp is None else [round(v, 3) for v in self.m.corrected(fp)]
            st["odom_raw"] = None if self.odom is None else [round(v, 3) for v in self.odom]
            st["odom_origin"] = None if self.odom_origin is None else [round(v, 3) for v in self.odom_origin]
            st["tick_ms_max"] = int(1000 * max(self.tick_dt)) if self.tick_dt else None
        self.status_pub.publish(String(data=json.dumps(st, ensure_ascii=False)))


def main():
    rclpy.init()
    n = C05Planner()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    try:
        ex.spin()
    finally:
        n.destroy_node()
        rclpy.shutdown()
