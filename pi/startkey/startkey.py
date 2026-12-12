#!/usr/bin/env python3
"""C05 start key: use the Raspberry Pi 5 on-board power button as the start button.

Short press  (< SHORT_MAX s)       -> call std_srvs/Trigger /c05/start (planner v0.2)
Long press   (held >= LONG_MIN s)  -> publish std_msgs/String on /c05/restart (data = --restart-data)

v0.3.13 --select (competition): BEFORE the first start, a press held SELECT_MIN..SELECT_MAX s
(1.5-4 s, counted at release) switches to the next mode: plan1 -> plan2 -> ... -> explore ->
stable -> plan1 (run_planner.sh next restarts the planner, ~10 s). Then the green ACT light
and the robot's buzzer say which mode is armed:
  plan N  : N slow blinks / N beeps
  explore : light on for 2 s / one long tone
  stable  : 10 fast blinks / error tone
After the first start a long press is the restart for the 2nd attempt, as before.

The input device is grabbed exclusively (EVIOCGRAB) while this runs, so the desktop
(labwc -> pwrkey -> pishutdown / shutdown) never sees the key. Run it on the host wrapped
in `systemd-inhibit --what=handle-power-key` so logind cannot power off either
(see run_startkey.sh). No third-party packages needed.

  python3 startkey.py --dry-run     # no ROS, just print what would be sent
"""
import argparse
import fcntl
import json
import os
import select
import struct
import subprocess
import sys
import time

EV_KEY = 1
KEY_POWER = 116
EVIOCGRAB = 0x40044590
EVENT_FMT = "llHHi"  # struct input_event on 64-bit: timeval(2 x long), type, code, value
EVENT_SIZE = struct.calcsize(EVENT_FMT)
RUN_PLANNER = "/root/ros2_ws/c05_ours/run_planner.sh"
LED = "/sys/class/leds/ACT"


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
        self.sound = None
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
        try:
            from turtlebot3_msgs.srv import Sound
            self.Sound = Sound
            self.sound = self.node.create_client(Sound, "/sound")
        except ImportError:
            self.sound = None
        # v0.3.13: planner state (for the siren while a run is going)
        self.planner_state = None
        self.state_t = 0.0

        def on_status(msg):
            try:
                self.planner_state = json.loads(msg.data).get("state")
                self.state_t = time.monotonic()
            except (ValueError, AttributeError):
                pass
        self.node.create_subscription(String, "/c05/planner_status", on_status, 1)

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

    def beep(self, value):
        """turtlebot3 OpenCR buzzer: 1 ON, 2 LOW_BATTERY, 3 ERROR, 4 BUTTON1, 5 BUTTON2."""
        if self.dry or self.sound is None or not self.sound.service_is_ready():
            return
        req = self.Sound.Request()
        req.value = value
        self.sound.call_async(req)
        self.rclpy.spin_once(self.node, timeout_sec=0.02)

    def spin(self):
        if not self.dry:
            self.rclpy.spin_once(self.node, timeout_sec=0.0)


class Light:
    """Green ACT LED on the Pi; its normal trigger (disk activity) is put back after each signal."""

    def __init__(self, path=LED):
        self.path = path
        self.trigger = None
        try:
            with open(os.path.join(path, "trigger")) as f:
                cur = [t for t in f.read().split() if t.startswith("[")]
            self.trigger = cur[0].strip("[]") if cur else "mmc0"
        except OSError:
            self.path = None

    def _w(self, name, val):
        try:
            with open(os.path.join(self.path, name), "w") as f:
                f.write(val)
            return True
        except OSError:
            return False

    def pattern(self, steps):
        """steps: [(on: bool, seconds), ...]"""
        if self.path is None or not self._w("trigger", "none"):
            for on, dt in steps:
                time.sleep(dt)
            return
        for on, dt in steps:
            self._w("brightness", "1" if on else "0")
            time.sleep(dt)
        self._w("brightness", "0")
        self._w("trigger", self.trigger or "mmc0")


def signal_mode(pub, light, line):
    """line: 'MODE <name> <idx> <count> ARMED|FAILED ...' from run_planner.sh"""
    parts = line.split()
    name = parts[1] if len(parts) > 1 else "?"
    ok = len(parts) > 4 and parts[4] == "ARMED"
    if not ok:
        pub.log(f"mode switch FAILED: {line}")
        pub.beep(2)
        light.pattern([(True, 0.05), (False, 0.05)] * 20)
        return
    if name.startswith("plan") and name[4:].isdigit():
        n = int(name[4:])
        steps = []
        for _ in range(n):
            pub.beep(4)
            steps += [(True, 0.35), (False, 0.35)]
        light.pattern(steps)
    elif name == "explore":
        pub.beep(1)
        light.pattern([(True, 2.0)])
    elif name == "stable_explore":
        pub.beep(3)
        light.pattern([(True, 0.08), (False, 0.08)] * 10 + [(False, 0.4), (True, 2.0)])
        pub.beep(1)
    else:   # stable
        pub.beep(3)
        light.pattern([(True, 0.08), (False, 0.08)] * 10)


def run_select(arg):
    try:
        out = subprocess.run(["bash", RUN_PLANNER, arg], capture_output=True, text=True, timeout=45).stdout
    except (OSError, subprocess.TimeoutExpired) as e:
        return f"MODE ? 0 0 FAILED ({e})"
    lines = [ln for ln in out.splitlines() if ln.startswith("MODE ")]
    return lines[-1] if lines else "MODE ? 0 0 FAILED (no output)"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--no-stdin-watch", action="store_true", help="do not exit when stdin closes")
    ap.add_argument("--verbose",action="store_true", help="log every raw input event")
    ap.add_argument("--device", default=None)
    ap.add_argument("--restart-before-start", action="store_true",
                    help="allow a long press before any start press (default: ignored, so a long press cannot start a run)")
    ap.add_argument("--short-max", type=float, default=0.6,
                    help="max hold (s) for a start press (v0.3.13: 0.6, was 1.0; a 0.9 s 'long' press started run 56)")
    ap.add_argument("--long-min", type=float, default=2.0, help="hold (s) that fires restart")
    ap.add_argument("--cooldown", type=float, default=1.5, help="ignore presses for this long after an action")
    ap.add_argument("--select", action="store_true", help="v0.3.13: before start, hold 1.5-4 s = next mode")
    ap.add_argument("--select-min", type=float, default=1.5)
    ap.add_argument("--select-max", type=float, default=4.0)
    ap.add_argument("--no-siren", action="store_true", help="v0.3.13: no ambulance-style buzzer during the run")
    ap.add_argument("--siren-period", type=float, default=0.5, help="s between the two alternating tones")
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
    light = Light()
    pub.log(f"ready on {dev} (grabbed). short<{a.short_max}s start, hold>={a.long_min}s restart"
            + (f", before start hold {a.select_min}-{a.select_max}s = next mode" if a.select else ""))
    if a.select and not a.dry_run:
        if pub.sound is not None:          # let the sound service client connect
            pub.log("buzzer %s" % ("ready" if pub.sound.wait_for_service(timeout_sec=5.0) else "NOT available"))
        else:
            pub.log("buzzer: turtlebot3_msgs not importable")
        pub.spin()
        line = f"MODE {open('/tmp/c05_mode').read().strip()} 0 0 ARMED" if os.path.exists("/tmp/c05_mode") else ""
        if line:
            pub.log(f"current mode: {line.split()[1]}")
            signal_mode(pub, light, line)

    # run_startkey.sh uses `docker exec -i`: when the host wrapper dies our stdin closes, so we
    # exit and release the button instead of lingering in the container holding the grab.
    watch = [] if a.no_stdin_watch or sys.stdin is None or sys.stdin.isatty() else [sys.stdin.fileno()]
    down_at = None
    long_fired = False
    quiet_until = 0.0
    started = a.restart_before_start
    siren_next, siren_tone, siren_t0 = 0.0, 4, None
    try:
        while True:
            r, _, _ = select.select([fd] + watch, [], [], 0.05)
            now = time.monotonic()
            # v0.3.13 siren: BUTTON1 / BUTTON2 alternating, only while the planner says
            # 'running' (the 60 s run, also the 2nd attempt); capped at 62 s per run
            running = (not a.dry_run and pub.planner_state == "running" and now - pub.state_t < 1.0)
            if running and siren_t0 is None:
                siren_t0 = now
                pub.log("run going -> siren %s" % ("off (--no-siren)" if a.no_siren else "on"))
            elif not running and siren_t0 is not None:
                siren_t0 = None
                pub.log("run over -> siren stops")
            if not a.no_siren and running and now - siren_t0 < 62.0 and now >= siren_next:
                pub.beep(siren_tone)
                siren_tone = 9 - siren_tone      # 4 <-> 5
                siren_next = now + a.siren_period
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
                        elif a.select and not started and a.select_min <= held <= a.select_max:
                            pub.log(f"press {held:.2f}s -> next mode (planner restarts, ~10 s)")
                            line = run_select("next") if not a.dry_run else "MODE plan2 2 4 ARMED"
                            pub.log(line)
                            signal_mode(pub, light, line)
                            # presses made while switching are dropped
                            try:
                                while os.read(fd, EVENT_SIZE * 16):
                                    pass
                            except BlockingIOError:
                                pass
                            quiet_until = time.monotonic() + 0.5
                        else:
                            pub.log(f"press {held:.2f}s ignored (between short and long)")
            if down_at is not None and not long_fired and now - down_at >= a.long_min:
                if not started:
                    if not a.select:
                        long_fired = True
                        pub.log("long press ignored: no start press yet (restart is only for the 2nd attempt)")
                    elif now - down_at > a.select_max:
                        long_fired = True
                        pub.log(f"press over {a.select_max}s ignored (mode unchanged)")
                elif now >= quiet_until:
                    long_fired = True
                    pub.restart()
                    quiet_until = now + a.cooldown
                else:
                    long_fired = True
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
