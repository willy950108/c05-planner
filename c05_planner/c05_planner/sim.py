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
                 knock_p=0.92, odom_noise=0.0, ir_mode="off", line_corr=False,
                 cam_bias=(0.0, 0.0, 0.0), async_plan=False, far_dets=False, start_err=(0.0, 0.0, 0.0),
                 det_range=2.35, det_half=0.6):
        self.f = field or Field()
        self.rng = random.Random(seed)
        self.bottles = [SimBottle(*b) for b in bottles]
        self.det_p, self.noise, self.knock_p = det_p, noise, knock_p
        self.odom_noise = odom_noise   # 1.0 = realistic TB3 drift (see run())
        self.ir_mode = ir_mode         # off | latch | correct
        self.line_corr = line_corr     # camera black-line localisation
        self.cam_bias = cam_bias       # residual calibration error (dx, dy, dyaw)
        self.async_plan = async_plan   # emulate the ROS node's background planner
        self.far_dets = far_dets       # emulate the real vision: far, noisy, duplicated boxes
        self.start_err = start_err     # true start pose - nominal (hand placement), m, m, rad
        self.det_range, self.det_half = det_range, det_half   # far_dets: max range (m), half angle (rad)

    def detect(self, pose, cam):
        out = []
        for b in self.bottles:
            if self.far_dets:
                r = math.hypot(b.x - pose[0], b.y - pose[1])
                a = math.atan2(b.y - pose[1], b.x - pose[0]) - pose[2]
                a = (a + math.pi) % (2 * math.pi) - math.pi
                if 0.3 < r < self.det_range and abs(a) < self.det_half:
                    for _ in range(2 if self.rng.random() < 0.2 else 1):   # duplicate boxes
                        sd = 0.02 + 0.06 * r
                        out.append({"color": "fallen" if b.fallen else b.color,
                                    "x": b.x + self.rng.gauss(0, sd), "y": b.y + self.rng.gauss(0, sd)})
                continue
            if not cam.sees(pose, b.x, b.y):
                continue
            r = math.hypot(b.x - pose[0], b.y - pose[1])
            if self.rng.random() > self.det_p * (1.0 if r < 0.9 else 0.6):
                continue
            sd = self.noise + 0.03 * r
            out.append({"color": "fallen" if b.fallen else b.color,
                        "x": b.x + self.rng.gauss(0, sd), "y": b.y + self.rng.gauss(0, sd)})
        return out

    def line_points(self, pose, cam, step=0.03, noise=0.01, outlier=0.15):
        """What the line detector would return: points on painted lines inside
        the reliable view (robot frame), with noise, a calibration bias and
        some outliers (shadows, logo, bottle edges)."""
        x, y, yaw = pose
        f = self.f
        segs = list(f.segments.values()) + [(0, f.lhw, f.W, f.lhw), (0, f.H - f.lhw, f.W, f.H - f.lhw),
                                            (f.lhw, 0, f.lhw, f.H), (f.W - f.lhw, 0, f.W - f.lhw, f.H)]
        hd = f.cfg.get("diamond_half_diagonal", 0.16)
        for dx, dy in f.diamonds:   # the detector also sees diamonds (matcher must ignore)
            v = [(dx, dy + hd), (dx + hd, dy), (dx, dy - hd), (dx - hd, dy)]
            segs += [(v[i][0], v[i][1], v[(i + 1) % 4][0], v[(i + 1) % 4][1]) for i in range(4)]
        world = []
        for x1, y1, x2, y2 in segs:
            n = max(1, int(math.hypot(x2 - x1, y2 - y1) / step))
            for k in range(n + 1):
                px, py = x1 + (x2 - x1) * k / n, y1 + (y2 - y1) * k / n
                if cam.reliable(pose, px, py):
                    world.append((px, py))
        cx, cy, r = f.circle
        for k in range(int(2 * math.pi * r / step)):
            a = k * step / r
            px, py = cx + r * math.cos(a), cy + r * math.sin(a)
            if cam.reliable(pose, px, py):
                world.append((px, py))
        c, s = math.cos(yaw), math.sin(yaw)
        bdx, bdy, bth = self.cam_bias
        cb, sb = math.cos(bth), math.sin(bth)
        out = []
        for px, py in world:
            fx = c * (px - x) + s * (py - y) + self.rng.gauss(0, noise)
            ly = -s * (px - x) + c * (py - y) + self.rng.gauss(0, noise)
            out.append((cb * fx - sb * ly + bdx, sb * fx + cb * ly + bdy))
        for _ in range(int(len(out) * outlier) + (2 if self.rng.random() < 0.3 else 0)):
            r_ = self.rng.uniform(0.4, 0.9)
            a = self.rng.uniform(-0.5, 0.5)
            out.append((r_ * math.cos(a), r_ * math.sin(a)))
        if len(out) > 150:
            out = self.rng.sample(out, 150)
        return out

    def _inner_hit(self, x, y, yaw, i):
        """Guard latches on inner lines; diamonds are allowed (yellow passage)."""
        fx, ly = self.f.ir_points[i]
        c, s = math.cos(yaw), math.sin(yaw)
        px, py = x + c * fx - s * ly, y + s * fx + c * ly
        hd = self.f.cfg.get("diamond_half_diagonal", 0.16)
        for dx, dy in self.f.diamonds:
            if abs(px - dx) + abs(py - dy) < hd + 0.03:
                return False
        return True

    def score(self):
        s = sum(RULES["values"][b.color] for b in self.bottles if b.fallen)
        if sum(1 for b in self.bottles if b.fallen and b.color == "red") >= 6:
            s += RULES["red_bonus"]
        return s

    def run(self, mission, dt=0.05, verbose=False):
        mission.prestart()
        mission.async_plan = self.async_plan
        x, y, yaw = mission.start_pose
        nominal = (x, y, yaw)
        x, y, yaw = x + self.start_err[0], y + self.start_err[1], yaw + self.start_err[2]
        # bring-up: the camera runs ~2 s in the start zone before the button
        if hasattr(mission, "observe_armed"):
            for k in range(20):
                if self.line_corr and getattr(mission, "start_placement", "ruler") == "hand":
                    mission.line_update(self.line_points((x, y, yaw), mission.cam), nominal)
                # detections are seen from the true pose, placed with the believed one
                dets = []
                for d in self.detect((x, y, yaw), mission.cam):
                    c, s_ = math.cos(yaw), math.sin(yaw)
                    fx = c * (d["x"] - x) + s_ * (d["y"] - y)
                    ly = -s_ * (d["x"] - x) + c * (d["y"] - y)
                    bp = mission.corrected(nominal)
                    cb, sb = math.cos(bp[2]), math.sin(bp[2])
                    dets.append({"color": d["color"], "x": bp[0] + cb * fx - sb * ly, "y": bp[1] + sb * fx + cb * ly})
                mission.observe_armed(-2.0 + 0.1 * k, mission.corrected(nominal), dets)
        mission.run_start(0.0)
        t = 0.0
        v_cur = w_cur = 0.0
        out = None
        trace = []
        last_move_t, last_xy = 0.0, (x, y)
        # believed (odometry) pose drifts away from the true pose
        bx, by, byaw = nominal     # odometry starts at the NOMINAL start pose
        es = self.rng.gauss(0, 0.02 * self.odom_noise)     # wheel-scale error
        ew = self.rng.gauss(0, 0.015 * self.odom_noise)    # yaw-rate scale error (IMU fused)
        wb = self.rng.gauss(0, 0.003 * self.odom_noise)    # yaw bias rad/s
        while mission.state == "running":
            pose = (x, y, yaw)
            dets_true = self.detect(pose, mission.cam) if int(t / dt) % 2 == 0 else []
            # detections are measured relative to the robot, so they inherit the pose error
            dets = []
            for d in dets_true:
                c, s_ = math.cos(yaw), math.sin(yaw)
                fx = c * (d["x"] - x) + s_ * (d["y"] - y)
                ly = -s_ * (d["x"] - x) + c * (d["y"] - y)
                cb, sb = math.cos(byaw), math.sin(byaw)
                dets.append({"color": d["color"], "x": bx + cb * fx - sb * ly, "y": by + sb * fx + cb * ly})
            if self.line_corr and int(t / dt) % 4 == 0:      # 5 Hz
                mission.line_update(self.line_points((x, y, yaw), mission.cam), (bx, by, byaw))
            if self.ir_mode == "correct":
                mission.ir_update(self.f.ir_black(x, y, yaw), (bx, by, byaw))
            v, w = mission.step(t, (bx, by, byaw), dets)
            if self.async_plan and int(t / dt) % 4 == 3:     # result arrives ~0.2 s later
                import contextlib
                mission.plan_worker(contextlib.nullcontext())
            # simple acceleration limits
            # measured through the team's Guard (2026-12-09): first-order lag
            # ~0.13 s, steady w ~0.95 x command, coast after stop ~0.13 x w
            v_cur += (v - v_cur) * min(1.0, dt / 0.15)
            w_cur += (0.95 * w - w_cur) * min(1.0, dt / 0.13)
            nx = x + v_cur * math.cos(yaw) * dt
            ny = y + v_cur * math.sin(yaw) * dt
            nyaw = yaw + w_cur * dt
            bv = v_cur * (1 + es) + self.rng.gauss(0, 0.003 * self.odom_noise)
            bw = w_cur * (1 + ew) + wb
            bx += bv * math.cos(byaw) * dt
            by += bv * math.sin(byaw) * dt
            byaw += bw * dt
            reason = self.f.footprint_out(nx, ny, nyaw, prev_center=(x, y))
            if not reason and self.ir_mode == "latch" and any(
                    b for i, b in enumerate(self.f.ir_black(nx, ny, nyaw))
                    if self._inner_hit(nx, ny, nyaw, i)):
                reason = "IR latch (Guard stops the run)"
            if not reason and v_cur < -1e-3 and mission.forward_only:
                reason = "reverse command rejected"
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
                "drift_cm": round(100 * math.hypot(mission.corrected((bx, by, byaw))[0] - x,
                                                   mission.corrected((bx, by, byaw))[1] - y), 1),
                "line_fixes": mission.line_fixes,
                "tracks": len(mission.sb.bottles),
                "max_tracks": getattr(mission, "_max_tracks", None),
                "ir_fixes": mission.ir_fixes,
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
