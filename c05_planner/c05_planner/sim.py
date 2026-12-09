"""Simple simulator for the C05 field: unicycle robot, camera with misses and
noise, bottles that fall when the footprint hits them, referee out-checks."""
import math
import random

from .field import Field, RULES, footprint_corners
from .mission import Mission

BOTTLE_R = 0.033


class SimBottle:
    def __init__(self, color, x, y, label=None):
        self.color, self.x, self.y, self.label = color, x, y, label
        self.fallen = False


def point_in_rect(px, py, x, y, yaw, fp, pad):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - x, py - y
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    f, b, w = fp
    return -b - pad <= lx <= f + pad and -w - pad <= ly <= w + pad


class Sim:
    def __init__(self, bottles, field=None, seed=0, det_p=0.85, noise=0.02,
                 knock_p=0.92, odom_noise=0.0):
        self.f = field or Field()
        self.rng = random.Random(seed)
        self.bottles = [SimBottle(*b) for b in bottles]
        self.det_p, self.noise, self.knock_p = det_p, noise, knock_p
        self.odom_noise = odom_noise

    def detect(self, pose, cam):
        out = []
        for b in self.bottles:
            if not cam.sees(pose, b.x, b.y):
                continue
            r = math.hypot(b.x - pose[0], b.y - pose[1])
            if self.rng.random() > self.det_p * (1.0 if r < 0.9 else 0.6):
                continue
            sd = self.noise + 0.03 * r
            out.append({"color": "fallen" if b.fallen else b.color,
                        "x": b.x + self.rng.gauss(0, sd), "y": b.y + self.rng.gauss(0, sd)})
        return out

    def score(self):
        s = sum(RULES["values"][b.color] for b in self.bottles if b.fallen)
        if sum(1 for b in self.bottles if b.fallen and b.color == "red") >= 6:
            s += RULES["red_bonus"]
        return s

    def run(self, mission, dt=0.05, verbose=False):
        mission.prestart()
        x, y, yaw = mission.start_pose
        mission.run_start(0.0)
        t = 0.0
        v_cur = w_cur = 0.0
        out = None
        trace = []
        last_move_t, last_xy = 0.0, (x, y)
        while mission.state == "running":
            pose = (x, y, yaw)
            dets = self.detect(pose, mission.cam) if int(t / dt) % 2 == 0 else []
            v, w = mission.step(t, pose, dets)
            # simple acceleration limits
            v_cur += max(-0.5 * dt * 4, min(0.5 * dt * 4, v - v_cur))
            w_cur += max(-6 * dt, min(6 * dt, w - w_cur))
            nx = x + v_cur * math.cos(yaw) * dt
            ny = y + v_cur * math.sin(yaw) * dt
            nyaw = yaw + w_cur * dt
            reason = self.f.footprint_out(nx, ny, nyaw, prev_center=(x, y))
            x, y, yaw = nx, ny, nyaw
            if reason:
                out = reason
                break
            for b in self.bottles:
                if not b.fallen and point_in_rect(b.x, b.y, x, y, yaw, self.f.fp, BOTTLE_R):
                    if self.rng.random() < self.knock_p:
                        b.fallen = True
                    else:  # pushed a bit
                        b.x += 0.03 * math.cos(yaw)
                        b.y += 0.03 * math.sin(yaw)
            if math.hypot(x - last_xy[0], y - last_xy[1]) > 0.01 or abs(w_cur) > 0.2:
                last_move_t, last_xy = t, (x, y)
            if t - last_move_t > 10.0:
                out = "stationary 10 s"
                break
            trace.append((round(t, 2), round(x, 3), round(y, 3), round(yaw, 3)))
            t += dt
            if t > mission.run_time + 1:
                break
        return {"score": self.score(), "believed": mission.sb.score(), "out": out,
                "fallen": sum(b.fallen for b in self.bottles), "mode": mission.mode,
                "trace": trace, "t": round(t, 1)}


def practice_layout(path=None):
    import json
    cm = {"藍": "blue", "紅": "red", "黃": "yellow", "綠": "green"}
    if path:
        data = json.load(open(path, encoding="utf-8"))
        out = [(cm.get(b["color"], b["color"]), b["x_cm"] / 100, b["y_cm"] / 100, b["id"])
               for b in data["bottles"]]
    else:
        from .practice import PRACTICE
        out = list(PRACTICE)
    return out


def perturb(layout, field, rng, frac=1 / 3.0):
    """Move ~1/3 of the bottles to random legal-ish spots (as the referees will)."""
    lay = list(layout)
    idx = rng.sample(range(len(lay)), int(round(len(lay) * frac)))
    for i in idx:
        c, _, _, lab = lay[i]
        for _ in range(200):
            x, y = rng.uniform(0.08, field.W - 0.08), rng.uniform(0.08, field.H - 0.08)
            cx, cy, r = field.circle
            if math.hypot(x - cx, y - cy) < r + 0.08:
                continue
            if all(math.hypot(x - o[1], y - o[2]) > 0.15 for o in lay):
                break
        lay[i] = (c, x, y, lab)
    return lay
