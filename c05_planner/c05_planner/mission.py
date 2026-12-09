"""Mission executive: ROS-free. The ROS node (and the simulator) call
prestart() during bring-up and step() at ~20 Hz after the start button.

Flow agreed with the team:
  bring-up (camera, base) -> prestart(): read the photo file if present,
  build the scoreboard and pre-compute the first route -> ARMED.
  start button -> run_start(now) -> step() until the 60 s clock ends.
"""
import json
import math
import os

from .field import Field, RULES
from .scoreboard import Scoreboard
from .planner import Planner, Camera

COLOR_ALIASES = {"藍": "blue", "紅": "red", "黃": "yellow", "綠": "green",
                 "blue": "blue", "red": "red", "yellow": "yellow", "green": "green",
                 "b": "blue", "r": "red", "y": "yellow", "g": "green"}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def load_prior_file(path, field):
    """Accepts the photo tool JSON or bottle-coordinates.json.
    Returns (bottles, problems). bottles = [(color, x_m, y_m, label)]."""
    problems = []
    if not path or not os.path.isfile(path):
        return None, ["no file"]
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
    except Exception as e:  # bad JSON -> Mode A
        return None, ["unreadable: %s" % e]
    raw = data.get("bottles", data if isinstance(data, list) else [])
    out = []
    for i, b in enumerate(raw):
        c = COLOR_ALIASES.get(str(b.get("color", "")).strip().lower(),
                              COLOR_ALIASES.get(str(b.get("color", "")).strip()))
        if "x_m" in b:
            x, y = float(b["x_m"]), float(b["y_m"])
        elif "x_cm" in b:
            x, y = float(b["x_cm"]) / 100.0, float(b["y_cm"]) / 100.0
        elif "x" in b:
            x, y = float(b["x"]), float(b["y"])
            if x > 5 or y > 5:  # looks like cm
                x, y = x / 100.0, y / 100.0
        else:
            problems.append("bottle %d has no coordinates" % i)
            continue
        if c is None:
            problems.append("bottle %d unknown color %r" % (i, b.get("color")))
            continue
        if not (0 <= x <= field.W and 0 <= y <= field.H):
            problems.append("bottle %d outside field (%.2f, %.2f)" % (i, x, y))
            continue
        out.append((c, x, y, b.get("id") or b.get("label")))
    if len(out) < 5:
        problems.append("only %d usable bottles" % len(out))
        return None, problems
    return out, problems


class Mission:
    def __init__(self, field=None, start="left", prior_file=None, mode="auto",
                 run_time=RULES["run_time"], v_max=0.21, w_max=2.0,
                 stuck_time=5.0, replan_period=1.0, log=print):
        self.f = field or Field()
        self.start_name = start
        self.prior_file = prior_file
        self.req_mode = mode            # auto | explore | prior
        self.run_time = run_time
        self.v_max, self.w_max = v_max, w_max
        self.stuck_time = stuck_time
        self.replan_period = replan_period
        self.log = log
        self.sb = Scoreboard()
        self.cam = Camera()
        self.pl = Planner(self.f, self.sb, self.cam, v=v_max * 0.9, w=w_max * 0.8)
        self.state = "init"
        self.mode = None
        self.route = []
        self.path = []
        self.target = None
        self.t0 = None
        self.last_replan = -1e9
        self.dirty = True
        self.hist = []          # (t, x, y, cmd_v)
        self.recover_until = None
        self.explore_phase = None
        self.time_offset = 0.0  # second attempt continues the clock
        self.next_leg = None

    # ------------------------------------------------------------------ setup
    def prestart(self, pose=None):
        """Call during bring-up, before the start button."""
        self.pl.set_lap(self.start_name)
        sx, sy, syaw = self.f.starts[self.start_name]
        self.start_pose = pose or (sx, sy, math.radians(syaw))
        bottles, problems = (None, ["mode=explore"])
        if self.req_mode in ("auto", "prior"):
            bottles, problems = load_prior_file(self.prior_file, self.f)
        if bottles:
            self.mode = "B-prior"
            for c, x, y, label in bottles:
                self.sb.add_prior(c, x, y, 0.95, "photo", label)
            if problems:
                self.log("prior file warnings: %s" % problems)
        else:
            self.mode = "A-explore"
            if self.req_mode == "prior":
                self.log("prior file unusable (%s) -> falling back to Mode A" % problems)
            # soft priors: yellow in the diamonds, green inside the obstacle zones
            for dx, dy in self.f.diamonds:
                self.sb.add_prior("yellow", dx, dy, 0.8, "prior", "diamond")
            for z in self.f.zones:
                x0, y0, x1, y1 = z["bounds"]
                self.sb.add_prior("green", (x0 + x1) / 2, (y0 + y1) / 2, 0.5, "prior", "zone " + z["name"])
        self.route = self.pl.solve(self.start_pose, self.run_time - 1.0,
                                   explore=True, budget_s=1.5)
        self.state = "armed"
        self.log("ARMED mode=%s route=%d nodes est %.1f pts in %.1f s" % (
            self.mode, len(self.route), getattr(self.pl, "last_route_value", 0),
            getattr(self.pl, "last_route_time", 0)))
        return self.mode

    def run_start(self, now):
        self.t0 = now - self.time_offset
        self.state = "running"
        self.dirty = True

    def restart(self, now, start=None, bottles_reset=False):
        """Second attempt after going out: the robot is back in a start zone,
        the clock keeps running, points restart from zero. The bottle map is
        kept; fallen bottles are skipped unless the referees stand them up
        again (bottles_reset=True)."""
        elapsed = now - self.t0 if self.t0 is not None else 0.0
        self.start_name = start or self.start_name
        sx, sy, syaw = self.f.starts[self.start_name]
        self.start_pose = (sx, sy, math.radians(syaw))
        self.attempt = getattr(self, "attempt", 1) + 1
        for b in self.sb.bottles:
            if b.state == "fallen":
                if bottles_reset:
                    b.state, b.conf, b.attempts = "expected", 0.9, 0
                else:
                    b.counted_before = True   # cannot score again this attempt
            elif b.state == "hit_pending":
                b.state = "upright"
            b.attempts = 0 if b.state in ("upright", "expected") else b.attempts
        self.sb.attempt_start = len(self.sb.events)
        self.sb.score_offset = self.sb.score()
        self.pl.set_lap(self.start_name)
        self.target, self.path, self.route = None, [], []
        self.hist.clear()
        self.recover_until = None
        self.t0 = now - elapsed
        self.state = "running"
        self.dirty = True
        self.log("RESTART attempt %d from %s, %.1f s left" % (self.attempt, self.start_name, self.time_left(now)))

    def time_left(self, now):
        return self.run_time - (now - self.t0)

    # --------------------------------------------------------------- per tick
    def step(self, now, pose, detections=()):
        """pose = (x, y, yaw) in field frame (m, rad). detections in field frame:
        [{'color': 'blue'|'red'|'yellow'|'green'|'fallen', 'x':, 'y':}]
        Returns (v, w)."""
        if self.state != "running":
            return 0.0, 0.0
        tl = self.time_left(now)
        if tl <= 0:
            self.state = "done"
            self.log("time up, score %d" % self.sb.score())
            return 0.0, 0.0

        # perception -> scoreboard
        before = [(b.id, b.state) for b in self.sb.bottles]
        self.pl.cov.mark(pose)
        self.sb.update_detections(list(detections), now,
                                  lambda x, y: self.cam.reliable(pose, x, y))
        self.sb.tick(now)
        if [(b.id, b.state) for b in self.sb.bottles] != before:
            self.dirty = True

        # hit detection on the current target
        if self.target is not None and self.target.kind == "bottle":
            b = self.target.ref
            d = math.hypot(b.x - pose[0], b.y - pose[1])
            if d < 0.40 and self.next_leg is None and len(self.route) > 1 \
                    and self._same(self.route[0], self.target):
                nxt = self.route[1]
                self.next_leg = (nxt, self._plan_path((b.x, b.y, pose[2]), nxt))
            if d < 0.10 and b.state in ("upright", "expected"):
                self.sb.mark_hit(b, now)
                self.target = None
                if self.next_leg and self.next_leg[1]:
                    # flow straight into the next leg; full re-plan happens later
                    self.target, self.path = self.next_leg[0], list(self.next_leg[1])
                    self.route = self.route[1:]
                    self.last_replan = now
                else:
                    self.dirty = True
                self.next_leg = None
            elif b.state not in ("upright", "expected"):
                self.target = None
                self.dirty = True

        # recovery (anti-stuck) has priority
        if self.recover_until is not None:
            if now < self.recover_until[0]:
                return self.recover_until[1]
            self.recover_until = None
            self.dirty = True
        if self._stuck(now, pose):
            self.log("stuck -> back off")
            if self.target is not None and self.target.kind == "bottle":
                self.target.ref.attempts += 1
            self.target = None
            behind = (pose[0] - 0.12 * math.cos(pose[2]), pose[1] - 0.12 * math.sin(pose[2]))
            cmd = (-0.15, 0.0) if self.f.legal(*behind) else (0.0, self.w_max * 0.7)
            self.recover_until = (now + 0.8, cmd)
            self.hist.clear()
            return cmd

        # replan on events or periodically
        if self.target is None or self.dirty or now - self.last_replan > self.replan_period:
            self._replan(now, pose, tl)

        v, w = self._follow(now, pose)
        self.hist.append((now, pose[0], pose[1], v))
        return v, w

    # ---------------------------------------------------------------- helpers
    def _replan(self, now, pose, tl):
        cur = self.target
        route = self.pl.solve(pose, tl, explore=True, budget_s=0.15)
        self.last_replan = now
        self.dirty = False
        if not route:
            # nothing fits the estimate: still go for the closest bottle instead
            # of spinning (the time estimate is conservative)
            cands = self.pl.build_nodes(pose, explore=True)
            if cands:
                route = [min(cands, key=lambda n: self.pl.travel(pose[:2], (n.x, n.y)))]
            else:
                self.route, self.target, self.path = [], None, []
                return
        new = route[0]
        # hysteresis: keep the current target unless the new plan is clearly better
        if cur is not None and not self._same(cur, new):
            if any(self._same(cur, n) for n in route[:3]) and self.path:
                return
        if self.target is None or not self._same(self.target, new):
            self.explore_phase = None
            self.next_leg = None
        self.route = route
        self.target = new
        self.path = self._plan_path(pose, new) or []

    @staticmethod
    def _same(a, b):
        if a.kind != b.kind:
            return False
        if a.kind == "bottle":
            return a.ref is b.ref
        return a.ref == b.ref

    def _plan_path(self, pose, node):
        p = self.pl.path_to(pose, node)
        if p and node.kind == "bottle" and len(p) >= 2:
            # drive 6 cm through the bottle so the bumper really hits it
            ax, ay = p[-2]
            bx, by = p[-1]
            d = math.hypot(bx - ax, by - ay) or 1.0
            ex, ey = bx + 0.06 * (bx - ax) / d, by + 0.06 * (by - ay) / d
            if self.f.legal(ex, ey):
                p = p + [(ex, ey)]
        return p

    def _follow(self, now, pose):
        x, y, yaw = pose
        if self.target is None or not self.path:
            return 0.0, 0.9  # nothing to do: look around (never stand still 10 s)
        if self.target.kind == "explore":
            reach = 0.07 if self.target.yaw is not None else 0.12
            if self.target.yaw is None and math.hypot(self.target.x - x, self.target.y - y) < reach:
                if isinstance(self.target.ref, int):
                    self.pl.lap[self.target.ref][3] = True
                self.target = None
                self.dirty = True
                return self.v_max, 0.0
            if math.hypot(self.target.x - x, self.target.y - y) < reach or self.explore_phase:
                self.explore_phase = True
                err = wrap(self.target.yaw - yaw)
                if abs(err) < 0.12:
                    if isinstance(self.target.ref, int):
                        self.pl.lap[self.target.ref][3] = True
                    self.target = None
                    self.dirty = True
                    return 0.0, 0.0
                return 0.0, max(-self.w_max, min(self.w_max, 2.5 * err))
        # drop waypoints already reached
        while len(self.path) > 1 and math.hypot(self.path[0][0] - x, self.path[0][1] - y) < 0.06:
            self.path.pop(0)
        # corner-to-corner tracking: never aim past a corner (cutting corners
        # is how a line gets crossed near the tip of a wall)
        gx, gy = self.path[0]
        err = wrap(math.atan2(gy - y, gx - x) - yaw)
        if abs(err) > 0.5:
            w = math.copysign(self.w_max * 0.9, err)
            v = 0.07 if abs(err) < 1.6 else 0.0      # keep rolling through the turn
            if v and self._arc_safe(pose, v, w):
                return v, w
            return 0.0, w
        v = self.v_max * max(0.25, math.cos(err) ** 2)
        w = max(-self.w_max, min(self.w_max, 3.0 * err))
        if not self._arc_safe(pose, v, w):
            # would brush a line: turn on the spot toward the waypoint, and if
            # already aligned, re-plan; if that keeps failing, back off.
            self.blocked = getattr(self, "blocked", 0) + 1
            if self.blocked > 10:
                self.blocked = 0
                self.dirty = True
                behind = (x - 0.10 * math.cos(yaw), y - 0.10 * math.sin(yaw))
                if self.f.hard_ok(*behind):
                    self.recover_until = (now + 0.5, (-0.12, 0.0))
                    return -0.12, 0.0
            if abs(err) > 0.05:
                return 0.0, max(-self.w_max, min(self.w_max, 3.0 * err))
            return 0.0, 0.0
        self.blocked = 0
        if len(self.path) == 1 and math.hypot(gx - x, gy - y) < 0.03:
            self.path = []
            if self.target.kind == "bottle":
                self.dirty = True
        return v, w

    def _arc_safe(self, pose, v, w, horizon=0.5, n=10):
        x, y, yaw = pose
        dt = horizon / n
        for _ in range(n):
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw += w * dt
            if not self.f.hard_ok(x, y):
                return False
        return True

    def _stuck(self, now, pose):
        h = [e for e in self.hist if now - e[0] <= self.stuck_time]
        self.hist = h
        if not h or now - h[0][0] < self.stuck_time * 0.95:
            return False
        if min(abs(e[3]) for e in h) < 0.05:
            return False
        moved = max(math.hypot(e[1] - pose[0], e[2] - pose[1]) for e in h)
        return moved < 0.03

    def status(self, now=None):
        d = self.sb.summary()
        d.update({"state": self.state, "mode": self.mode,
                  "time_left": None if (self.t0 is None or now is None) else round(self.time_left(now), 1),
                  "target": None if self.target is None else {
                      "kind": self.target.kind, "x": round(self.target.x, 3), "y": round(self.target.y, 3),
                      "color": self.target.color},
                  "route": [[n.kind, n.color, round(n.x, 3), round(n.y, 3)] for n in self.route],
                  "path": [[round(p[0], 3), round(p[1], 3)] for p in self.path],
                  "bottles": [b.as_dict() for b in self.sb.bottles]})
        return d
