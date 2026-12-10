#!/usr/bin/env python3
"""C05 start key: use the Raspberry Pi 5 on-board power button as the start button.

Short press  (< SHORT_MAX s)       -> call std_srvs/Trigger /c05/start (planner v0.2)
Long press   (held >= LONG_MIN s)  -> publish std_msgs/String on /c05/restart (data = --restart-data)

The input device is grabbed exclusively (EVIOCGRAB) while this runs, so the desktop
(labwc -> pwrkey -> pishutdown / shutdown) never sees the key. Run it on the host wrapped
in `systemd-inhibit --what=handle-power-key` so logind cannot power off either
(see run_startkey.sh). No third-party packages needed.

  python3 startkey.py --dry-run     # no ROS, just print what would be sent
"""
import argparse
import fcntl
import os
import select
import struct
import sys
import time

EV_KEY = 1
KEY_POWER = 116
EVIOCGRAB = 0x40044590
EVENT_FMT = "llHHi"  # struct input_event on 64-bit: timeval(2 x long), type, code, value
EVENT_SIZE = struct.calcsize(EVENT_FMT)


def find_device(name="pwr_button"):
    block = {}
    with open("/proc/bus/input/devices") as f:
        for line in f.read().split("\n"):
            if line.startswith("N: Name="):
                block = {"name": line.split("=", 1)[1].strip('"')}
            elif line.startswith("H: Handlers=") and block.get("name") == name:
                for tok in line.split("=", 1)[1].split():
                    if tok.startswith("event"):
                        return "/dev/input/" + tok
    raise SystemExit(f"input device {name!r} not found")


class Publisher:
    def __init__(self, dry, start_topic, restart_topic, restart_data, trigger_srv):
        self.dry = dry
        self.restart_data = restart_data
        if dry:
            return
        import rclpy
        from std_msgs.msg import Empty, String
        self.rclpy, self.Empty, self.String = rclpy, Empty, String
        rclpy.init()
        self.node = rclpy.create_node("c05_startkey")
        self.pub_start = self.node.create_publisher(Empty, start_topic, 10) if start_topic else None
        self.pub_restart = self.node.create_publisher(String, restart_topic, 10)
        self.pub_event = self.node.create_publisher(String, "/c05/startkey/event", 10)
        self.trigger = None
        if trigger_srv:
            from std_srvs.srv import Trigger
            self.Trigger = Trigger
            self.trigger = self.node.create_client(Trigger, trigger_srv)

    def log(self, text):
        print(time.strftime("%H:%M:%S"), text, flush=True)
        if not self.dry:
            self.pub_event.publish(self.String(data=text))

    def start(self):
        self.log("SHORT press -> start")
        if self.dry:
            return
        # publish a few times so a late-matching subscriber still gets one; planner ignores repeats while running
        for _ in range(3 if self.pub_start else 0):
            self.pub_start.publish(self.Empty())
            self.rclpy.spin_once(self.node, timeout_sec=0.02)
        if self.trigger is not None:
            if self.trigger.wait_for_service(timeout_sec=0.5):
                fut = self.trigger.call_async(self.Trigger.Request())
                self.rclpy.spin_until_future_complete(self.node, fut, timeout_sec=1.0)
                r = fut.result()
                self.log(f"start service -> {r.success if r else None} {r.message if r else 'timeout'}")
            else:
                self.log("trigger service not available")

    def restart(self):
        self.log(f"LONG press -> restart '{self.restart_data}'")
        if not self.dry:
            self.pub_restart.publish(self.String(data=self.restart_data))

    def spin(self):
        if not self.dry:
            self.rclpy.spin_once(self.node, timeout_sec=0.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--no-stdin-watch", action="store_true", help="do not exit when stdin closes")
    ap.add_argument("--verbose",action="store_true", help="log every raw input event")
    ap.add_argument("--device", default=None)
    ap.add_argument("--restart-before-start", action="store_true",
                    help="allow a long press before any start press (default: ignored, so a long press cannot start a run)")
    ap.add_argument("--short-max", type=float, default=1.0, help="max hold (s) for a start press")
    ap.add_argument("--long-min", type=float, default=2.0, help="hold (s) that fires restart")
    ap.add_argument("--cooldown", type=float, default=1.5, help="ignore presses for this long after an action")
    ap.add_argument("--start-topic", default="", help="also publish std_msgs/Empty here (planner v0.1 style)")
    ap.add_argument("--restart-topic", default="/c05/restart")
    ap.add_argument("--restart-data", default="", help="\"\" = planner picks the other zone; left / right / left,reset")
    ap.add_argument("--trigger-service", default="/c05/start", help="std_srvs/Trigger called on start (planner v0.2); \"\" = off")
    a = ap.parse_args()

    dev = a.device or find_device()
    fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
    try:
        fcntl.ioctl(fd, EVIOCGRAB, 1)
    except OSError as e:
        # without the grab the desktop would see presses (2 presses = shutdown), so refuse to run
        raise SystemExit(f"could not grab {dev}: {e}; another program owns the button")
    pub = Publisher(a.dry_run, a.start_topic, a.restart_topic, a.restart_data, a.trigger_service)
    pub.log(f"ready on {dev} (grabbed). short<{a.short_max}s start, hold>={a.long_min}s restart")

    # run_startkey.sh uses `docker exec -i`: when the host wrapper dies our stdin closes, so we
    # exit and release the button instead of lingering in the container holding the grab.
    watch = [] if a.no_stdin_watch or sys.stdin is None or sys.stdin.isatty() else [sys.stdin.fileno()]
    down_at = None
    long_fired = False
    quiet_until = 0.0
    started = a.restart_before_start
    try:
        while True:
            r, _, _ = select.select([fd] + watch, [], [], 0.05)
            now = time.monotonic()
            if watch and watch[0] in r and not os.read(watch[0], 1024):
                pub.log("parent went away (stdin closed), exiting")
                break
            if fd in r:
                data = os.read(fd, EVENT_SIZE * 16)
                for i in range(0, len(data) - EVENT_SIZE + 1, EVENT_SIZE):
                    _, _, typ, code, val = struct.unpack_from(EVENT_FMT, data, i)
                    if a.verbose and typ:
                        pub.log(f"raw type={typ} code={code} value={val}")
                    if typ != EV_KEY or code != KEY_POWER:
                        continue
                    if val == 1 and down_at is None:
                        down_at, long_fired = now, False
                    elif val == 0 and down_at is not None:
                        held = now - down_at
                        down_at = None
                        if long_fired:
                            continue
                        if now < quiet_until:
                            pub.log(f"press {held:.2f}s ignored (cooldown)")
                        elif held < a.short_max:
                            pub.log(f"press {held:.2f}s")
                            pub.start()
                            started = True
                            quiet_until = now + a.cooldown
                        else:
                            pub.log(f"press {held:.2f}s ignored (between short and long)")
            if down_at is not None and not long_fired and now - down_at >= a.long_min:
                long_fired = True
                if not started:
                    pub.log("long press ignored: no start press yet (restart is only for the 2nd attempt)")
                elif now >= quiet_until:
                    pub.restart()
                    quiet_until = now + a.cooldown
            pub.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            fcntl.ioctl(fd, EVIOCGRAB, 0)
        except OSError:
            pass
        os.close(fd)


if __name__ == "__main__":
    main()
