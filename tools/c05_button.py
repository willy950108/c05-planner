#!/usr/bin/env python3
"""C05 start button + status light for the Raspberry Pi 5 (runs on the host
OS, outside the ROS container, started at boot by c05-button.service).

Default: the Pi 5's OWN power button and its green ACT LED - no wiring.
  short press (<1 s)   -> start   (only when the planner says ARMED)
  hold 1.5-4 s         -> before the start (ARMED): next remembered layout
                          A -> B -> C -> auto -> A; the light blinks 1/2/3
                          times for A/B/C (long flash = auto), then solid
                       -> after the start: restart (second attempt, other start zone)
  (never hold the power button 7 s or more: the firmware cuts power)
Fallback: an external button on a GPIO pin (--source gpio --pin N), which
also allows "hold 5 s -> stop".

Light: slow blink = planner not up yet, solid = ARMED (route ready),
       fast blink = running, double blink = finished / stopped.

The script GRABS the key device (EVIOCGRAB) so the desktop's pwrkey/pishutdown
never sees presses while it runs. If this script is not running, the key
behaves normally again (press twice = shutdown). Also set:
  sudo sed -i 's/^#\\?HandlePowerKey=.*/HandlePowerKey=ignore/' /etc/systemd/logind.conf
  sudo systemctl restart systemd-logind
  sudo apt install python3-evdev        # (gpio fallback: python3-gpiozero python3-lgpio)
"""
import argparse
import json
import socket
import subprocess
import threading
import time

ap = argparse.ArgumentParser()
ap.add_argument("--source", choices=["power", "gpio"], default="power")
ap.add_argument("--pin", type=int, default=5, help="GPIO for --source gpio (not 17/27/22/23: IR)")
ap.add_argument("--led", default="act", help="'act' = onboard green LED, a number = GPIO LED, 'none'")
ap.add_argument("--port", type=int, default=47805)
ap.add_argument("--container", default="humble")
ap.add_argument("--ros-setup", default="source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash")
a = ap.parse_args()


# ------------------------------------------------------------------ planner link
def udp(cmd, timeout=0.4):
    sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sk.settimeout(timeout)
    try:
        sk.sendto(cmd.encode(), ("127.0.0.1", a.port))
        return json.loads(sk.recv(512).decode())
    except (OSError, ValueError):
        return None
    finally:
        sk.close()


def send(cmd):
    r = udp(cmd)
    print(time.strftime("%H:%M:%S"), cmd, "->", r, flush=True)
    if r is not None:
        return
    ros = {"start": "ros2 service call /c05/start std_srvs/srv/Trigger",
           "stop": "ros2 service call /c05/stop std_srvs/srv/Trigger",
           "restart": "ros2 topic pub --once /c05/restart std_msgs/String \"data: ''\""}[cmd]
    print("UDP unreachable, using docker exec:", ros, flush=True)
    subprocess.Popen(["docker", "exec", a.container, "bash", "-lc", a.ros_setup + " && " + ros])


def on_hold(held):
    if a.source == "gpio" and held >= 5.0:
        send("stop")
    elif 1.5 <= held < (4.5 if a.source == "power" else 5.0):
        st = udp("status")
        if st and st.get("state") == "armed" and st.get("layouts", 0) >= 2:
            r = udp("layout next")
            print(time.strftime("%H:%M:%S"), "layout next ->", r, flush=True)
            if r and r.get("layout"):
                show_layout(r["layout"])
        else:
            send("restart")
    elif 0.03 <= held < 1.0:
        send("start")
    else:
        print("ignored press of %.1f s" % held, flush=True)


# ------------------------------------------------------------------ light
class ActLed:
    P = "/sys/class/leds/ACT/"

    def __init__(self):
        try:
            open(self.P + "trigger", "w").write("none")
            self.ok = True
        except OSError:
            self.ok = False

    def set(self, on):
        if self.ok:
            try:
                open(self.P + "brightness", "w").write("1" if on else "0")
            except OSError:
                pass


class GpioLed:
    def __init__(self, pin):
        from gpiozero import LED
        self.l = LED(pin)

    def set(self, on):
        self.l.on() if on else self.l.off()


class NoLed:
    def set(self, on):
        pass


led = ActLed() if a.led == "act" else NoLed() if a.led == "none" else GpioLed(int(a.led))


led_pause = [0.0]


def show_layout(lay):
    """Blink 1/2/3... times for layout A/B/C..., one long flash for auto."""
    led_pause[0] = time.time() + 3.0
    led.set(False)
    time.sleep(0.4)
    if lay == "auto":
        led.set(True); time.sleep(1.2); led.set(False)
    else:
        for _ in range(("ABCDEFGH".index(lay) + 1) if lay in "ABCDEFGH" and len(lay) == 1 else 1):
            led.set(True); time.sleep(0.25); led.set(False); time.sleep(0.3)
    time.sleep(0.5)
    led_pause[0] = 0.0


def led_loop():
    t = 0
    while True:
        r = udp("status")
        s = r.get("state") if r else None
        for _ in range(10):
            if time.time() < led_pause[0]:
                time.sleep(0.1)
                continue
            if s is None:
                on = (t // 5) % 2 == 0
            elif s == "armed":
                on = True
            elif s == "running":
                on = t % 2 == 0
            else:
                on = (t % 10) in (0, 2)
            led.set(on)
            t += 1
            time.sleep(0.1)


threading.Thread(target=led_loop, daemon=True).start()


# ------------------------------------------------------------------ button
def power_loop():
    import evdev
    from evdev import ecodes
    dev = None
    for path in evdev.list_devices():
        d = evdev.InputDevice(path)
        caps = d.capabilities().get(ecodes.EV_KEY, [])
        if ecodes.KEY_POWER in caps and ("pwr" in d.name.lower() or "power" in d.name.lower()
                                         or len(caps) <= 2):
            dev = d
            break
    if dev is None:
        raise SystemExit("power button input device not found (is this a Pi 5?)")
    # Take the key exclusively: on Pi OS with labwc, /usr/bin/pwrkey opens the
    # shutdown dialog on the 1st press and powers off on the 2nd, and logind
    # HandlePowerKey=ignore does not stop it. EVIOCGRAB keeps it from seeing presses.
    dev.grab()
    print("listening (grabbed) on", dev.path, dev.name, flush=True)
    t_down = None
    for ev in dev.read_loop():
        if ev.type == ecodes.EV_KEY and ev.code == ecodes.KEY_POWER:
            if ev.value == 1:
                t_down = time.time()
            elif ev.value == 0 and t_down is not None:
                on_hold(time.time() - t_down)
                t_down = None


def gpio_loop():
    from gpiozero import Button
    b = Button(a.pin, pull_up=True, bounce_time=0.05)
    t = [0.0]
    b.when_pressed = lambda: t.__setitem__(0, time.time())
    b.when_released = lambda: on_hold(time.time() - t[0])
    print("button on GPIO%d" % a.pin, flush=True)
    while True:
        time.sleep(1)


power_loop() if a.source == "power" else gpio_loop()
