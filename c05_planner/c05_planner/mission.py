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
import time

from .field import Field, RULES, seg_point_dist
from .scoreboard import Scoreboard
from . import photo_corr
from .planner import Planner, Camera

COLOR_ALIASES = {"藍": "blue", "紅": "red", "黃": "yellow", "綠": "green",
                 "blue": "blue", "red": "red", "yellow": "yellow", "green": "green",
                 "b": "blue", "r": "red", "y": "yellow", "g": "green"}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _bspline_step(P):
    """One cubic B-spline subdivision step, endpoints kept."""
    if len(P) < 3:
        return list(P)
    out = [P[0], ((P[0][0] + P[1][0]) / 2, (P[0][1] + P[1][1]) / 2)]
    for i in range(1, len(P) - 1):
        a, b, c = P[i - 1], P[i], P[i + 1]
        out.append(((a[0] + 6 * b[0] + c[0]) / 8, (a[1] + 6 * b[1] + c[1]) / 8))
        out.append(((b[0] + c[0]) / 2, (b[1] + c[1]) / 2))
    out.append(P[-1])
    return out


def _seg_proj(px, py, sg):
    x1, y1, x2, y2 = sg
    dx, dy = x2 - x1, y2 - y1
    L2 = dx * dx + dy * dy
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / L2))
    mx, my = x1 + t * dx, y1 + t * dy
    return mx, my, math.hypot(px - mx, py - my)


def _ransac_lines(Q, rng, max_lines=3, tol=0.015, min_pts=6, iters=60):
    """Greedy RANSAC: returns [(inlier_points, unit_direction)]."""
    pts = list(Q)
    out = []
    for _ in range(max_lines):
        if len(pts) < min_pts:
            break
        best = None
        for _ in range(iters):
            a, b_ = rng.sample(pts, 2)
            dx, dy = b_[0] - a[0], b_[1] - a[1]
            L = math.hypot(dx, dy)
            if L < 0.05:
                continue
            ux, uy = dx / L, dy / L
            inl = [p for p in pts if abs((p[0] - a[0]) * uy - (p[1] - a[1]) * ux) < tol]
            if best is None or len(inl) > len(best[0]):
                best = (inl, (ux, uy))
        if best is None or len(best[0]) < min_pts:
            break
        inl = best[0]
        # refit direction by PCA
        mx = sum(p[0] for p in inl) / len(inl)
        my = sum(p[1] for p in inl) / len(inl)
        sxx = sum((p[0] - mx) ** 2 for p in inl)
        syy = sum((p[1] - my) ** 2 for p in inl)
        sxy = sum((p[0] - mx) * (p[1] - my) for p in inl)
        th = 0.5 * math.atan2(2 * sxy, sxx - syy)
        out.append((inl, (math.cos(th), math.sin(th))))
        ids = set(map(id, inl))
        pts = [p for p in pts if id(p) not in ids]
    return out


def _solve3(A, b):
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for i in range(3):
        p = max(range(i, 3), key=lambda r: abs(M[r][i]))
        if abs(M[p][i]) < 1e-12:
            return None
        M[i], M[p] = M[p], M[i]
        for r in range(3):
            if r != i:
                f = M[r][i] / M[i][i]
                for k in range(i, 4):
                    M[r][k] -= f * M[i][k]
    return [M[i][3] / M[i][i] for i in range(3)]


def load_practice_files(paths, field, merge_r=0.10):
    """One or more practice-field photo JSONs (comma separated, or a list).
    Bottles of the same colour within merge_r in different photos are averaged;
    a bottle seen in only some photos is kept (it may have been hidden)."""
    if isinstance(paths, str):
        paths = [p.strip() for p in paths.split(",") if p.strip()]
    paths = paths or []
    groups, problems = [], []
    for p in paths:
        bs, pr = load_prior_file(p, field)
        if not bs:
            problems.append("%s: %s" % (p, pr))
            continue
        for c, x, y, label in bs:
            g = min((g for g in groups if g[0] == c), default=None,
                    key=lambda g: math.hypot(g[1] / g[3] - x, g[2] / g[3] - y))
            if g is not None and math.hypot(g[1] / g[3] - x, g[2] / g[3] - y) < merge_r:
                g[1] += x; g[2] += y; g[3] += 1
            else:
                groups.append([c, x, y, 1, label])
    return [(g[0], g[1] / g[3], g[2] / g[3], g[4]) for g in groups] or None, problems


def read_layouts_file(path):
    """Photo tool 'Plan A/B/C' combined file -> [(name, data)], else None."""
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
    except Exception:
        return None
    if isinstance(data, dict) and isinstance(data.get("layouts"), list):
        return [(str(l.get("plan") or "ABCDEFGH"[i]), l) for i, l in enumerate(data["layouts"])
                if isinstance(l, dict)]
    return None


def load_prior_file(path, field, data=None):
    """Accepts the photo tool JSON or bottle-coordinates.json.
    Returns (bottles, problems). bottles = [(color, x_m, y_m, label)]."""
    problems = []
    if data is None:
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
        pc = getattr(field, "photo_corr", None) or {}
        src = str(data.get("source", "")) if isinstance(data, dict) else ""
        if src != "photo":
            pc = dict(pc, on=False)     # only photo-tool files are corrected
        r = photo_corr.correct(c, x, y, pc, field.W, field.H)
        if r is None:
            problems.append("bottle %d outside field (%.2f, %.2f)" % (i, x, y))
            continue
        x, y, note = r
        if note:
            problems.append("bottle %s %s %s" % (b.get("id") or i, c, note))
        out.append((c, x, y, b.get("id") or b.get("label")))
    if len(out) < 5:
        problems.append("only %d usable bottles" % len(out))
        return None, problems
    return out, problems


class Mission:
    def __init__(self, field=None, start="left", prior_file=None, mode="auto",
                 run_time=RULES["run_time"], v_max=0.21, w_max=2.0, cruise_v=0.0, cruise_clear=0.10, cruise_slow=0.40, speed_preset="",
                 stuck_time=5.0, replan_period=1.0, log=print, forward_only=False,
                 cam_offset=0.06, plan_speed=0.15, plan_slack=0.10, wd_time=4.0,
                 practice_conf=0.6, practice_misses=3, layout_memory=True, practice_match_conf=0.9,
                 near_line_hits=True, reverse_turns=True, zone_retrace=True, manual_layout=True,
                 start_placement="ruler", rotate_odom=True,
                 target_lock=True, opportunistic=True, no_spin=True, corner_giveup=3.0, endgame_s=15.0,
                 corner_approach=False, line_max_yaw_deg=20.0,
                 field_clamp=True, cap_merge=True, far_range=0.0, reassoc_missing=True,
                 glance=True, glance_deg=40.0, glance_min_cells=20, glance_gap=6.0, scan_mid=True,
                 confirm_fallen=True, revisit_unconfirmed=False, collateral=True,
                 no_rehit=True, armed_route=False, on_the_way=0.0, red_hunt=5.0, lap_right_up=False,
                 time_cap=True, soft_margin=0.0, nudge=False,
                 route_continue=False, giveup_final=True, glance_after_s=5.0, circle_ortho=True,
                 drop_policy="route", plow_reach=True, line_max_total=0.45, confirm_down=False,
                 slip_detect=False, plow_front=None, plow_half=0.09,
                 relative_charge=True, edge_cap=5.0):
        self.f = field or Field()
        # v0.3.9 (user 12-11): the circle only limits by the orthographic rule
        # (never the whole footprint inside it); no 50 cm blanket skip
        self.circle_ortho = circle_ortho
        if circle_ortho:
            self.f.circle_mode = "footprint"
            self.f.circle_margin = max(self.f.circle_margin, 0.10)   # >= 10 cm from 'whole robot inside'
        self.start_name = start
        self.prior_file = prior_file
        self.req_mode = mode            # auto | explore | prior
        self.run_time = run_time
        self.v_max, self.w_max = v_max, w_max
        self.cruise_v = float(cruise_v or 0.0)   # v0.3.14-speed: 0 = off
        self.cruise_clear, self.cruise_slow, self.cruise_decel = cruise_clear, cruise_slow, 0.25
        self.cruise_ticks = 0
        self.turn_w_min = 0.25
        # v0.3.14-speed speed presets (param speed_preset; "" = use v_max/w_max/cruise_v as given)
        sp = str(speed_preset or "").strip().lower()
        if sp in ("cruise", "fast", "fast_cruise"):
            if sp.startswith("fast"):
                self.v_max, self.w_max, self.turn_w_min = 0.22, 1.3, 0.35
            if sp.endswith("cruise"):
                self.cruise_v = 0.26 if sp == "fast_cruise" else 0.24
            v_max, w_max = self.v_max, self.w_max
        elif sp not in ("", "normal"):
            log("speed_preset %r unknown -> normal" % sp)
        self.speed_preset = sp or "normal"
        self.stuck_time = stuck_time
        self.replan_period = replan_period
        self.log_lines = []          # every log line with run time, for the run record
        self._log_out = log
        self.log = self._log
        self.trace = []              # [t, x, y, yaw_deg, v, w, target, score] every 0.25 s
        self.sb = Scoreboard(practice_misses=practice_misses)
        # v0.3.3 (run 23): detections outside the field, colour caps, far tracks
        self.sb.field_wh = (self.f.W, self.f.H) if field_clamp else None
        self.sb.cap_merge = cap_merge
        self.sb.reassoc_missing = reassoc_missing
        self.sb.confirm_fallen = confirm_fallen
        self.sb.no_rehit = no_rehit
        self.sb.confirm_down = confirm_down
        self.armed_route = armed_route    # v0.3.4: keep re-planning while armed, leave at once on start
        self._armed_plan_t = -99.0
        # v0.3.5: total time near one target (< 0.45 m, never reset) before giving it up for good
        self.time_cap = time_cap
        self.time_caps = {"blue": 5.0, "red": 7.0, "yellow": 9.0, "green": 9.0}
        self._cap_last = None
        self.on_the_way = on_the_way      # v0.3.4: s of extra time allowed for a bottle next to the route
        self._armed_path = None
        self.sb.revisit_unconfirmed = revisit_unconfirmed
        self.sb.far_range = far_range
        # v0.3.3: glance sideways at unseen ground while driving; optional mid-field scans
        self.glance, self.glance_deg, self.glance_min_cells, self.glance_gap = \
            glance, glance_deg, glance_min_cells, glance_gap
        self.scan_mid = scan_mid
        self.scan_points = [[1.80, 0.40, False], [1.80, 1.60, False]]
        self._glance = None
        self._last_glance = -99.0
        # v0.3.3 (run 29): bottles lost right after our footprint brushed them = knocked, not missing
        self._recent = []
        self.sb.touched_fn = self._touched if collateral else None
        self.glances = 0
        self.practice_conf = practice_conf
        self.layout_memory, self.practice_match_conf = layout_memory, practice_match_conf
        self.layouts = None
        self.near_line_hits = near_line_hits   # relaxed last-35-cm run at bottles next to lines
        # reversing (only when forward_only=False, i.e. the Guard accepts linear.x < 0)
        self.reverse_turns, self.zone_retrace = reverse_turns, zone_retrace
        self.zone_trail, self.retrace = [], None
        self.manual_layout = manual_layout     # v0.3.1: pick layout A/B/C by hand before the start
        # v0.3.1: "ruler" = robot placed exactly at the start pose; "hand" = placed
        # by eye (+-3 cm / +-5 deg): the camera's line fixes are used already while
        # standing in the start zone, before the button
        self.start_placement = start_placement
        self.line_perp_only = "armed"          # armed | always | never (see line_update)
        self.rotate_odom = rotate_odom         # heading fixes rotate the odometry frame
        # v0.3.2: total heading correction before the camera fix is switched off
        # (was a fixed 8 deg; odometry was seen drifting 7-8 deg in 45 s)
        self.line_max_yaw = math.radians(line_max_yaw_deg)
        # v0.3.2 (runs 13-20)
        self.target_lock = target_lock         # A: keep the target until hit / gone
        self.lock_min_s, self.lock_gain = 1.5, 0.30
        self.opportunistic = opportunistic     # C: bottles that land in the plow count
        self.no_spin = no_spin                 # B: no route -> nearest bottle, not spinning
        self.corner_giveup = corner_giveup     # D: s close to a target without a hit, 0 = off
        self.endgame_s = endgame_s             # E: last s: no trips > 1.5 m (except red bonus), 0 = off
        self.corner_approach = corner_approach # D: straight 40 cm final run at bottles near lines
        self.dist_since_fix = 0.0
        self._last_xy = None
        self.cam = Camera(offset=cam_offset)
        self.forward_only = forward_only     # team Guard rejects linear.x < 0
        # route time estimate uses the MEASURED dynamics, not the caps: on the real
        # car the mean speed stays ~0.13 m/s even with v_max 0.22 (turn lag,
        # coast, alignment), so a higher cap must not make the route longer.
        self.plan_speed, self.plan_slack = plan_speed, plan_slack
        self.pl = Planner(self.f, self.sb, self.cam, v=min(v_max * 0.9, plan_speed),
                          w=min(w_max * 0.8, 0.8), hit_overhead=0.8)
        if soft_margin > 0:
            self.pl.grid.apply_soft_margin(soft_margin)   # v0.3.7: keep ordinary legs off the lines
        # v0.3.9 (runs 32-36 logs): keep the plan when a target drops instead of
        # grabbing the nearest bottle; a given-up bottle stays given up; no glance at the start
        self.route_continue, self.giveup_final, self.glance_after_s = route_continue, giveup_final, glance_after_s
        # target dropped: "nearest" (v0.3.2), "route" (next stop of the plan), "best" (best points/s now)
        self.drop_policy = "route" if route_continue else drop_policy
        # v0.3.10 (v0.3.9 batch): plow geometry, plow-only final approach, line limit, slip escape
        self.plow_front = self.f.fp[0] if plow_front is None else plow_front   # centre -> plow face (m)
        self.plow_half = plow_half
        self.plow_reach = plow_reach
        self.line_max_total = line_max_total
        self.slip_detect = slip_detect
        self._slip_hist = []
        self._wiggle = None
        self.slips = 0
        # v0.3.11: line-side / corner bottles: last leg from the camera's relative
        # bearing+range (not field coordinates), and a shorter time cap
        self.relative_charge = relative_charge
        self.edge_cap = edge_cap
        self._charge_meas = None
        self._charge = None
        self.charges = 0
        # v0.3.13 (runs 46-55 review, user decisions 12-11); False / 0 = v0.3.12 behaviour
        self.charge_confirm = True      # A2: a charge that stopped short is NOT a hit (yellow: look again)
        self.charge_min_frac = 0.80     # A2: share of the planned distance that counts as finished
        self.charge_stall_s = 1.2       # A4: no 4 cm of progress for this long in a charge -> blocked, next try
        self.zone_line_need = 0.02      # A7b: green in a zone: centre may come this close to a line (part of the robot over it)
        self.swing = True               # A3: swing the plow after a hit when the next leg goes straight on
        self.swing_rad = 0.30
        self.keep_merged_target = True  # C2: red / yellow target merged into another track -> keep that track
        self._swing = None
        self.swings = 0
        self.blocked_charges = 0
        if not glance:
            self.scan_mid = False   # glance:=false turns every extra look off (run 44)
        self.nudge = nudge          # v0.3.7: bend the path a little to hit a bottle 8-20 cm beside it
        if circle_ortho:
            self.pl.circle_keepout = -self.f.circle[2]     # bottles anywhere outside... or on the circle: legality decides
        self.pl.red_hunt = red_hunt               # v0.3.4: value of finding the last red (6th red + bonus)
        self.pl.lap_right_up = lap_right_up       # v0.3.4: right start sweeps up the right side first
        self.state = "init"
        self.mode = None
        self.route = []
        self.path = []
        self.target = None
        self.t0 = None
        self.last_replan = -1e9
        self.dirty = True
        self.hist = []          # (t, x, y, cmd_v)
        self.wd_time = wd_time  # no-progress watchdog (rules: 10 s still = run over)
        self.wd_anchor = self.wd_until = None
        self.recover_until = None
        self.explore_phase = None
        self.time_offset = 0.0  # second attempt continues the clock
        self.next_leg = None
        self.async_plan = False
        self.plan_request = None
        self.solve_ms = 0
        self.last_pose = None
        self.corr = [0.0, 0.0, 0.0]  # odometry correction (dx, dy, dyaw) from camera lines / IR
        self.line_fixes = 0
        self.ir_prev = [False] * 4
        self.ir_fixes = 0

    # ------------------------------------------------------------------ setup
    def prestart(self, pose=None):
        """Call during bring-up, before the start button."""
        self.pl.set_lap(self.start_name)
        sx, sy, syaw = self.f.starts[self.start_name]
        self.start_pose = pose or (sx, sy, math.radians(syaw))
        bottles, problems = (None, ["mode=explore"])
        pf = str(self.prior_file or "")
        if self.req_mode in ("auto", "prior") and ";" not in pf and "," not in pf \
                and pf and os.path.isfile(pf) and read_layouts_file(pf):
            # a Plan A/B/C file from the photo tool: several remembered layouts
            self.req_mode = "practice"
        if self.req_mode in ("auto", "prior"):
            bottles, problems = load_prior_file(self.prior_file, self.f)
        if self.req_mode == "practice":
            # practice-field photo(s) as a SOFT prior: the referees move ~1/3
            # of the bottles, so every bottle must be confirmed by the camera
            # and is dropped quickly when its spot is in view and empty
            groups = []
            for g in str(self.prior_file or "").split(";"):
                g = g.strip()
                if not g:
                    continue
                multi = read_layouts_file(g) if ("," not in g and os.path.isfile(g)) else None
                if multi:
                    groups += multi            # (name, data) from a Plan A/B/C file
                else:
                    groups.append(("ABCDEFGH"[len(groups) % 8], g))
            pb, problems = (None, ["no file"])
            names = []
            if len(groups) >= 2 and self.layout_memory:
                lays = []
                for name, g in groups:
                    lb, pr = (load_prior_file(None, self.f, data=g) if isinstance(g, dict)
                              else load_practice_files(g, self.f))
                    if lb:
                        lays.append(lb)
                        names.append(name)
                    else:
                        problems.append(pr)
                if len(lays) >= 2:
                    from .layouts import LayoutMemory
                    self.mode = "C-practice"
                    self.layouts = LayoutMemory(self, lays, names=names)
                    self.layouts.precompute(lambda: self.pl.solve(
                        self.start_pose, self._plan_time(self.run_time), explore=True, budget_s=0.8))
                    self.layouts.install_blend()
                    self.log("layout memory: %d layouts, routes precomputed" % len(lays))
                elif lays:
                    pb = lays[0]
            elif groups:
                g0 = groups[0][1]
                pb, problems = (load_prior_file(None, self.f, data=g0) if isinstance(g0, dict)
                                else load_practice_files(g0, self.f))
            if self.mode == "C-practice":
                pass
            elif pb:
                self.mode = "C-practice"
                for c, x, y, label in pb:
                    self.sb.add_prior(c, x, y, self.practice_conf, "practice", label)
                self.log("practice prior: %d bottles%s" % (len(pb), (" warnings %s" % problems) if problems else ""))
            else:
                self.log("practice files unusable (%s) -> Mode A" % problems)
        if self.mode == "C-practice":
            pass
        elif bottles:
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
            # v0.3.15 (12/12 venue): diamonds can hold any colour, yellow is not fixed there
            for dx, dy in (self.f.diamonds if getattr(self, "diamond_prior", False) else ()):
                self.sb.add_prior("yellow", dx, dy, 0.8, "prior", "diamond")
            for z in self.f.zones:
                x0, y0, x1, y1 = z["bounds"]
                self.sb.add_prior("green", (x0 + x1) / 2, (y0 + y1) / 2, 0.5, "prior", "zone " + z["name"])
        self.route = self.pl.solve(self.start_pose, self._plan_time(self.run_time),
                                   explore=True, budget_s=1.5)
        self.state = "armed"
        self.log("ARMED mode=%s route=%d nodes est %.1f pts in %.1f s" % (
            self.mode, len(self.route), getattr(self.pl, "last_route_value", 0),
            getattr(self.pl, "last_route_time", 0)))
        return self.mode

    def corrected(self, raw):
        tx, ty, th = self.corr
        if self.rotate_odom and th:
            # map <- odometry is a full 2D transform: a heading fix also turns
            # the direction of all later odometry motion (v0.3.1, flag)
            c, s = math.cos(th), math.sin(th)
            return (c * raw[0] - s * raw[1] + tx, s * raw[0] + c * raw[1] + ty, wrap(raw[2] + th))
        return (raw[0] + tx, raw[1] + ty, wrap(raw[2] + th))

    def _corr_after(self, x, y, dx, dy, dth):
        """New corr after a step (dx, dy, dth) computed at corrected pose (x, y)."""
        tx, ty, th = self.corr
        if not self.rotate_odom:
            return [tx + dx, ty + dy, th + dth]
        c, s = math.cos(dth), math.sin(dth)
        return [x + c * (tx - x) - s * (ty - y) + dx, y + s * (tx - x) + c * (ty - y) + dy, th + dth]

    def line_update(self, pts, raw_pose, gate=0.15, min_inliers=8, gain=0.8,
                    max_step=0.02, max_turn=math.radians(0.7), lam=5.0, ang_tol=math.radians(8),
                    max_total=None):
        """Camera black-line points (robot frame) -> pose correction.
        1) RANSAC fits up to 3 straight lines in the points (a shadow blob or
           the logo rarely forms a clean 2 cm straight line);
        2) each fitted line must match a KNOWN straight map line (walls, outer
           frame; diamonds and circle excluded) in direction (+-15 deg) and
           distance (gate) - otherwise it is ignored;
        3) one damped Gauss-Newton point-to-line step on the matched points."""
        if max_total is None:
            max_total = getattr(self, "line_max_total", 0.25)
        if pts is None or len(pts) < min_inliers:
            return False
        x, y, yaw = self.corrected(raw_pose)
        c, s = math.cos(yaw), math.sin(yaw)
        Q = []
        for px, py in pts:
            qx, qy = x + c * px - s * py, y + s * px + c * py
            if any(abs(qx - dx) + abs(qy - dy) < 0.24 for dx, dy in self.f.diamonds):
                continue
            Q.append((qx, qy))
        lines = _ransac_lines(Q, self._rng())
        segs = self._map_lines()
        A = [[lam, 0.0, 0.0], [0.0, lam, 0.0], [0.0, 0.0, lam * 0.2]]
        b = [0.0, 0.0, 0.0]
        n_in = 0
        for inl, (ux, uy) in lines:
            best = None
            for sg in segs:
                sx, sy = sg[2] - sg[0], sg[3] - sg[1]
                L = math.hypot(sx, sy)
                cosang = abs(ux * sx + uy * sy) / L
                if cosang < math.cos(ang_tol):
                    continue
                ds = [_seg_proj(qx, qy, sg) for qx, qy in inl]
                md = sum(d[2] for d in ds) / len(ds)
                # the detected line must overlap the painted segment
                if md < gate and (best is None or md < best[0]):
                    best = (md, sg, ds)
            if best is None:
                continue
            perp = self.line_perp_only == "always" or (self.line_perp_only == "armed" and self.state == "armed")
            for (qx, qy), (mx, my, d) in zip(inl, best[2]):
                if perp:
                    # distance to the INFINITE line: a point past the painted
                    # end must not pull the pose along the line (it is not
                    # observable from one line and the error would stick)
                    sg = best[1]
                    sx, sy = sg[2] - sg[0], sg[3] - sg[1]
                    L2 = sx * sx + sy * sy
                    t = ((qx - sg[0]) * sx + (qy - sg[1]) * sy) / L2
                    mx, my = sg[0] + t * sx, sg[1] + t * sy
                    d = math.hypot(qx - mx, qy - my)
                if d < 1e-6:
                    continue
                nx, ny = (qx - mx) / d, (qy - my) / d
                J = (nx, ny, nx * -(qy - y) + ny * (qx - x))
                for i in range(3):
                    b[i] -= J[i] * d
                    for j in range(3):
                        A[i][j] += J[i] * J[j]
                n_in += 1
        if n_in < min_inliers:
            return False
        sol = _solve3(A, b)
        if sol is None:
            return False
        dx, dy, dth = (gain * v for v in sol)
        n = math.hypot(dx, dy)
        if n > max_step:
            dx, dy = dx * max_step / n, dy * max_step / n
        dth = max(-max_turn, min(max_turn, dth))
        # sanity: a correction that runs away means wrong matches or a bad
        # camera calibration -> stop trusting the camera for this run
        nc = self._corr_after(x, y, dx, dy, dth)
        # total correction measured where the robot is (with rotate_odom the
        # translation part alone grows with the distance from the origin)
        _c, _s = math.cos(nc[2]), math.sin(nc[2])
        px = (_c * raw_pose[0] - _s * raw_pose[1] + nc[0]) if self.rotate_odom else raw_pose[0] + nc[0]
        py = (_s * raw_pose[0] + _c * raw_pose[1] + nc[1]) if self.rotate_odom else raw_pose[1] + nc[1]
        if math.hypot(px - raw_pose[0], py - raw_pose[1]) > max_total or \
                abs(nc[2]) > self.line_max_yaw:
            if not getattr(self, "line_disabled", False):
                self.log("line correction disabled: total correction too large %s" % (self.corr,))
            self.line_disabled = True
            return False
        if getattr(self, "line_disabled", False):
            return False
        self.corr = nc
        self.line_fixes += 1
        self.dist_since_fix = 0.0
        return True

    def _rng(self):
        if not hasattr(self, "_r"):
            import random
            self._r = random.Random(7)
        return self._r

    def _map_lines(self):
        if not hasattr(self, "_ml"):
            f = self.f
            self._ml = list(f.segments.values()) + [
                (0, f.lhw, f.W, f.lhw), (0, f.H - f.lhw, f.W, f.H - f.lhw),
                (f.lhw, 0, f.lhw, f.H), (f.W - f.lhw, 0, f.W - f.lhw, f.H)]
        return self._ml

    def ir_update(self, states, raw_pose, gain=0.7, gate=0.09):
        """IR as a localisation aid, not a kill switch: when a sensor starts
        reading black, the robot knows that sensor is on a painted line, so
        the pose is pulled toward the nearest line by the perpendicular gap."""
        x, y, yaw = self.corrected(raw_pose)
        c, s = math.cos(yaw), math.sin(yaw)
        for i, (st, pts) in enumerate(zip(states, self.f.ir_points)):
            if st and not self.ir_prev[i]:
                px, py = x + c * pts[0] - s * pts[1], y + s * pts[0] + c * pts[1]
                qx, qy, d = self.f.nearest_line_point(px, py)
                if self.f.lhw < d < gate:
                    k = gain * (d - self.f.lhw) / d
                    self.corr[0] += k * (qx - px)
                    self.corr[1] += k * (qy - py)
                    self.ir_fixes += 1
            self.ir_prev[i] = bool(st)

    def select_layout(self, arg):
        """Before the start: 'A'/'B'/'C'... picks a remembered layout by hand,
        'next' cycles A->B->C->auto->A, 'auto' goes back to automatic matching.
        Returns the current choice ('A', 'B', ... or 'auto')."""
        lm = self.layouts
        if lm is None or not self.manual_layout:
            return None
        cur = getattr(lm, "manual", None)
        if self.state == "armed":
            n = len(lm.layouts)
            a = str(arg).strip().lower()
            if a == "next":
                k = 0 if cur is None else (cur + 1 if cur + 1 < n else None)
            elif a == "auto":
                k = None
            elif a.upper() in [x.upper() for x in lm.names]:
                k = [x.upper() for x in lm.names].index(a.upper())
            else:
                k = cur
            if k != cur or a != "next":
                lm.select(k)
            cur = k
        return "auto" if cur is None else lm.names[cur]

    def observe_armed(self, now, pose, detections=()):
        """Camera frames while standing in the start zone before the start
        button: fill the scoreboard and, with several remembered layouts,
        pick the matching one (and its precomputed route) before moving."""
        if self.state != "armed":
            return
        dets = []
        for d in detections:
            d = dict(d)
            d.setdefault("r", math.hypot(d["x"] - pose[0], d["y"] - pose[1]))
            dets.append(d)
        self.sb.update_detections(dets, now, lambda x, y: self.cam.reliable(pose, x, y))
        if self.layouts is not None:
            self.layouts.update(True)
        if self.armed_route and now - self._armed_plan_t >= 1.0 and (
                self.layouts is None or self.layouts.chosen is None):
            # v0.3.4: what the camera sees before the whistle updates the
            # route and the first path, so the robot leaves on the start press
            self._armed_plan_t = now
            sp = self.start_pose
            route = self.pl.solve(sp, self._plan_time(self.run_time), explore=True, budget_s=0.3)
            if route:
                self.route = route
                self._armed_path = (route[0], self._plan_path(sp, route[0], route[1] if len(route) > 1 else None))

    def run_start(self, now):
        self.t0 = now - self.time_offset
        self.state = "running"
        self.dirty = True
        if self.layouts is not None and self.layouts.chosen is not None and self.route:
            # matched while standing still: drive off on the precomputed route
            self._apply_route(self.route, now, self.start_pose)
        elif self.armed_route and self.route and self._armed_path and self._armed_path[0] is self.route[0]:
            self._apply_route(self.route, now, self.start_pose, path=self._armed_path[1])
            self.log("start: leaving on the route planned while armed (%d nodes)" % len(self.route))

    def restart(self, now, start=None, bottles_reset=False):
        """Second attempt after going out: the robot is back in a start zone,
        the clock keeps running, points restart from zero. The bottle map is
        kept; fallen bottles are skipped unless the referees stand them up
        again (bottles_reset=True)."""
        if self.t0 is None or self.state not in ("running", "done", "stopped"):
            self.log("restart ignored: no run has started yet (state %s)" % self.state)
            return False
        elapsed = now - self.t0
        # team rule: the second attempt starts from the OTHER start zone
        self.start_name = start or ("left" if self.start_name == "right" else "right")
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
        self.corr = [0.0, 0.0, 0.0]
        self.target, self.path, self.route = None, [], []
        self.hist.clear()
        self.recover_until = None
        self.wd_anchor = self.wd_until = None
        self.plan_pending_since = None
        self.trace = []
        self.retrace, self.zone_trail = None, []
        self.t0 = now - elapsed
        self.state = "running"
        self.dirty = True
        self.log("RESTART attempt %d from %s, %.1f s left" % (self.attempt, self.start_name, self.time_left(now)))
        return True

    def time_left(self, now):
        return self.run_time - (now - self.t0)

    # --------------------------------------------------------------- per tick
    def step(self, now, pose, detections=()):
        """pose = (x, y, yaw) in field frame (m, rad). detections in field frame:
        [{'color': 'blue'|'red'|'yellow'|'green'|'fallen', 'x':, 'y':}]
        Returns (v, w).

        Wrapped by the no-progress watchdog: the rules end the run after 10 s
        without moving, so whatever the planner does (exception, empty route,
        planner thread starved, path refused), after wd_time seconds without
        5 cm of travel the robot drives itself out of the spot."""
        if self.state != "running":
            self.wd_anchor = None
            return 0.0, 0.0
        try:
            v, w = self._step_core(now, pose, detections)
        except Exception as e:      # never let a planner bug freeze the robot
            self.log("step error: %r" % (e,))
            self.target, self.path, self.dirty = None, [], True
            v, w = 0.0, 0.0
        if self.state != "running":
            return v, w
        v, w = self._watchdog(now, pose, v, w)
        try:
            self._record(now, self.corrected(pose), v, w)
        except Exception:
            pass
        return v, w

    def _log(self, msg):
        t = None if getattr(self, "t0", None) is None else round(getattr(self, "_now", 0.0) - self.t0, 2)
        self.log_lines.append((t, msg))
        self._log_out(msg)

    def _record(self, now, pose, v, w):
        if self.trace and now - self._trace_t < 0.25:
            return
        self._trace_t = now
        tg = self.target
        self.trace.append([round(now - (self.t0 or 0.0), 2), round(pose[0], 3), round(pose[1], 3),
                           round(math.degrees(pose[2]), 1), round(v, 3), round(w, 3),
                           None if tg is None else [tg.kind, tg.color, round(tg.x, 2), round(tg.y, 2)],
                           self.sb.score()])

    def run_record(self):
        """Everything needed to review / tune a run afterwards (saved by the node)."""
        lm = self.layouts
        return {"mode": self.mode, "start": self.start_name, "attempt": getattr(self, "attempt", 1),
                "params": {k: getattr(self, k, None) for k in (
                    "v_max", "w_max", "forward_only", "plan_speed", "plan_slack", "wd_time",
                    "near_line_hits", "reverse_turns", "zone_retrace", "layout_memory",
                    "time_cap", "nudge", "armed_route", "on_the_way", "glance", "scan_mid",
                    "drop_policy", "giveup_final", "glance_after_s", "circle_ortho",
                    "plow_reach", "plow_front", "plow_half", "line_max_total", "slip_detect",
                    "relative_charge", "edge_cap", "charge_confirm", "charge_min_frac", "charge_stall_s",
                    "zone_line_need", "swing", "swing_rad", "keep_merged_target")},
                "v0313": {"swings": self.swings, "blocked_charges": self.blocked_charges,
                          "yellow_fixed": getattr(self.sb, "yellow_fixed", None),
                          "planner": {k: getattr(self.pl, k, None) for k in (
                              "sixth_red_boost", "red_frac", "green_zone_s", "green_first_r", "unvisited_bonus",
                              "route_commit", "endgame_red_any", "endgame_skip_edge_blue")}},
                "photo_corr": {k: v for k, v in getattr(self.f, "photo_corr", {}).items() if k != "yellow_at"},
                "time_cap_drops": getattr(self, "time_cap_drops", 0),
                "cruise": {"preset": self.speed_preset, "v_max": self.v_max, "w_max": self.w_max,
                           "cruise_v": self.cruise_v, "ticks": self.cruise_ticks},
                  "nearest_fallbacks": getattr(self, "nearest_fallbacks", 0), "slips": self.slips, "charges": self.charges,
                "planner": {k: getattr(self.pl, k, None) for k in (
                    "yellow_bonus", "explore_discount", "hit_overhead", "max_attempts", "circle_keepout")},
                "layout": None if lm is None else {"chosen": lm.chosen, "scores": lm.scores,
                                                   "manual": getattr(lm, "manual", None)},
                "status": self.status(self._now if hasattr(self, "_now") else None),
                "events": self.sb.events, "log": self.log_lines, "trace": self.trace,
                "watchdog_escapes": getattr(self, "wd_count", 0), "line_fixes": self.line_fixes}

    def _watchdog(self, now, raw, v, w):
        # progress is measured on raw odometry: the line correction can shift
        # the corrected pose while the wheels stand still
        x, y = raw[0], raw[1]
        pose = self.corrected(raw)
        a = getattr(self, "wd_anchor", None)
        if a is None or math.hypot(x - a[1], y - a[2]) > 0.05:
            self.wd_anchor = (now, x, y)
            self.wd_until = None
            return v, w
        if getattr(self, "wd_until", None) is not None:
            if now < self.wd_until:
                return self._escape(pose)
            # escape window over without 5 cm of progress: try again soon
            self.wd_until = None
            self.wd_anchor = (now - self.wd_time + 1.0, a[1], a[2])
            return v, w
        if now - a[0] > self.wd_time:
            self.wd_count = getattr(self, "wd_count", 0) + 1
            self.log("watchdog: no progress for %.1f s at (%.2f, %.2f) -> escape #%d"
                     % (now - a[0], x, y, self.wd_count))
            if self.target is not None and self.target.kind == "bottle":
                self.target.ref.attempts += 1
            self.target, self.path, self.route = None, [], []
            self.next_leg, self.recover_until = None, None
            self.hist.clear()
            self.dirty = True
            self.wd_until = now + 3.0
            self.wd_head = self._open_heading(pose)
            self.wd_pdir = None
            return self._escape(pose)
        return v, w

    def _free_ahead(self, x, y, h, check, max_d=0.4):
        free = 0.0
        while free < max_d and check(x + (free + 0.05) * math.cos(h), y + (free + 0.05) * math.sin(h), h):
            free += 0.05
        return free

    def _open_heading(self, pose):
        """Heading with the most free straight-line room, preferring small turns."""
        x, y, yaw = pose
        best = None
        for k in range(0, 13):
            for sgn in ((1,) if k in (0, 12) else (1, -1)):
                h = yaw + sgn * k * math.pi / 12
                free = self._free_ahead(x, y, h, self.f.pose_ok)
                sc = free - 0.03 * k
                if best is None or sc > best[0]:
                    best = (sc, h)
        return best[1]

    def _escape(self, pose):
        """Forward-only escape: turn to the open heading, then drive into it."""
        x, y, yaw = pose
        err = wrap(self.wd_head - yaw)
        out_free = lambda px, py, ph: self.f.footprint_out(px, py, ph) is None
        if abs(err) < 0.25:
            for v in (0.10, 0.06):
                ww = max(-self.w_max, min(self.w_max, 2.0 * err))
                if self._arc_safe(pose, v, ww):
                    return v, ww
            if self._free_ahead(x, y, yaw, out_free, 0.05) >= 0.05:
                return 0.05, 0.0
        # pivot: keep one direction; prefer a sweep that keeps the margins,
        # else one that at least never touches a line
        pref = 1 if err >= 0 else -1
        order = (self.wd_pdir, -self.wd_pdir) if self.wd_pdir else (pref, -pref)
        for check in (self.f.pose_ok, out_free):
            for sgn in order:
                span = abs(err) if sgn == pref else 2 * math.pi - abs(err)
                n = int(span / 0.1) + 1
                if all(check(x, y, yaw + sgn * 0.1 * k) for k in range(n + 1)):
                    self.wd_pdir = sgn
                    return 0.0, sgn * self._turn_rate(span)
        arc = self._margin_exit(pose)
        if arc != (0.0, 0.0):
            return arc
        # last resort: a slow turn is still movement (10 s rule)
        self.wd_pdir = self.wd_pdir or pref
        return 0.0, self.wd_pdir * 0.4

    def _step_core(self, now, pose, detections=()):
        if self.state != "running":
            return 0.0, 0.0
        pose = self.corrected(pose)
        if self._last_xy is not None:
            self.dist_since_fix += math.hypot(pose[0] - self._last_xy[0], pose[1] - self._last_xy[1])
            self._odo_total = getattr(self, "_odo_total", 0.0) + math.hypot(pose[0] - self._last_xy[0],
                                                                            pose[1] - self._last_xy[1])
        self._last_xy = (pose[0], pose[1])
        self.last_pose = pose
        tl = self.time_left(now)
        if tl <= 0:
            self.state = "done"
            self.log("time up, score %d" % self.sb.score())
            return 0.0, 0.0

        # perception -> scoreboard
        if not self._recent or now - self._recent[-1][0] >= 0.1:
            self._recent.append((now, pose[0], pose[1], pose[2]))
            while self._recent and now - self._recent[0][0] > 12.0:
                self._recent.pop(0)
        before = [(b.id, b.state) for b in self.sb.bottles]
        self.pl.cov.mark(pose)
        dets = []
        for d in detections:
            d = dict(d)
            d.setdefault("r", math.hypot(d["x"] - pose[0], d["y"] - pose[1]))
            dets.append(d)
        self.sb.update_detections(dets, now,
                                  lambda x, y: self.cam.reliable(pose, x, y))
        self.sb.tick(now)
        if self.layouts is not None and self.layouts.update(False):
            self.dirty = True
        if [(b.id, b.state) for b in self.sb.bottles] != before:
            self.dirty = True

        self._keep_merged_target()
        # hit detection on the current target
        if self.target is not None and self.target.kind == "bottle":
            b = self.target.ref
            d = math.hypot(b.x - pose[0], b.y - pose[1])
            if d < 0.40 and self.next_leg is None and len(self.route) > 1 \
                    and self._same(self.route[0], self.target):
                nxt = self.route[1]
                if self.async_plan:
                    # computed by the background planner, not in the control tick
                    self.next_leg = (nxt, None)
                    self.leg_request = (nxt, (b.x, b.y, pose[2]))
                else:
                    self.next_leg = (nxt, self._plan_path((b.x, b.y, pose[2]), nxt))
            live = ("upright", "expected") + (("missing",) if self.sb.missing_candidates else ()) \
                + (("fallen",) if self.sb.revisit_unconfirmed and getattr(b, "assumed", False) else ())
            # v0.3.5: time cap per bottle (counts every tick within 0.45 m, backing off does not reset it)
            if self.time_cap and b.state in live and d < 0.45:
                dt = 0.0 if self._cap_last is None else min(0.2, max(0.0, now - self._cap_last))
                b.engaged = getattr(b, "engaged", 0.0) + dt
                cap = self.time_caps.get(b.color, 6.0)
                if self.edge_cap and self._edge_bottle(b):
                    cap = min(cap, self.edge_cap)
                if b.engaged > cap:
                    b.attempts = max(b.attempts, 99)
                    self.time_cap_drops = getattr(self, "time_cap_drops", 0) + 1
                    self.log("time cap: giving up %s bottle at (%.2f, %.2f) after %.1f s close"
                             % (b.color, b.x, b.y, b.engaged))
                    self.target, self.path, self.dirty = None, [], True
                    self._near_since = None
                    b = None
            # v0.3.2 D: close to the target for corner_giveup s without a hit -> give up on it
            if b is None:
                pass
            elif d < 0.30 and b.state in live and self.corner_giveup > 0:
                if getattr(self, "_near_since", None) is None or self._near_ref is not b:
                    self._near_since, self._near_ref = now, b
                elif now - self._near_since > self.corner_giveup:
                    b.attempts = max(b.attempts, 99) if self.giveup_final else b.attempts + 1
                    self.log("gave up on %s bottle at (%.2f, %.2f): %.1f s close without a hit"
                             % (b.color, b.x, b.y, now - self._near_since))
                    self._near_since = None
                    self.target, self.path, self.dirty = None, [], True
                    b = None
            elif d >= 0.30:
                self._near_since = None
            if b is None:
                pass
            elif (d < 0.10 or self._in_plow(pose, b)) and b.state in live:
                self._near_since = None
                self.sb.mark_hit(b, now)
                if self.zone_retrace and not self.forward_only and self.f.in_zone(pose[0], pose[1]) \
                        and len(self.zone_trail) >= 2:
                    # back out the way we came in, then carry on
                    pre = getattr(self, "_pre_zone", None)
                    self.retrace = list(reversed(self.zone_trail)) + ([pre] if pre else [])
                    self.log("zone retrace: backing out along %d remembered points" % len(self.retrace))
                self.target = None
                through = getattr(self, "path_through", None)
                if through is not None and len(self.route) > 1 and self.route[1] is through and self.path:
                    # the path already curves through the bottle toward the next one
                    self.target = through
                    self.route = self.route[1:]
                    self.path_through = None
                    self.last_replan = now
                elif self.next_leg and self.next_leg[1]:
                    # flow straight into the next leg; full re-plan happens later
                    self.target, self.path = self.next_leg[0], list(self.next_leg[1])
                    self.route = self.route[1:]
                    self.last_replan = now
                else:
                    self.dirty = True
                self.next_leg = None
                if self.retrace is None:
                    self._start_swing(now, pose)
            elif b.state not in live:
                self.target = None
                self.dirty = True
        # v0.3.2 C: any other standing bottle that ends up in the plow counts too
        if self.opportunistic:
            for ob in self.sb.bottles:
                if ob.state in ("upright", "expected") and (self.target is None or self.target.kind != "bottle"
                                                           or ob is not self.target.ref) \
                        and self._in_plow(pose, ob):
                    self.sb.mark_hit(ob, now)
                    self.dirty = True
                    self.log("opportunistic hit: %s at (%.2f, %.2f)" % (ob.color, ob.x, ob.y))

        self._now = now
        self._cap_last = now
        if self.circle_ortho:
            self.f.pose_unc = self.pose_uncertainty()
        if self.nudge and self.target is not None and self.path:
            self._nudge(pose)
        # obstacle-zone route memory: remember how we drove in
        if self.zone_retrace and not self.forward_only:
            if self.f.in_zone(pose[0], pose[1]):
                if not self.zone_trail or math.hypot(pose[0] - self.zone_trail[-1][0],
                                                     pose[1] - self.zone_trail[-1][1]) > 0.03:
                    self.zone_trail.append((pose[0], pose[1]))
            elif self.retrace is None:
                self.zone_trail = []
                self._pre_zone = (pose[0], pose[1])
            if self.retrace is not None:
                cmd = self._retrace_step(pose)
                if cmd is not None:
                    return cmd
        # v0.3.10: wheel slip (bottle under the plow): odometry runs on but every
        # bottle the camera sees stays at the same range -> wiggle free, drop the target
        if self.slip_detect:
            if self._wiggle:
                while self._wiggle and now >= self._wiggle[0][0]:
                    self._wiggle.pop(0)
                if self._wiggle:
                    return self._wiggle[0][1]
            rmin = min((d["r"] for d in dets if d.get("color") != "fallen" and d.get("r", 9.0) < 1.3), default=None)
            self._slip_hist.append((now, getattr(self, "_odo_total", 0.0), rmin))
            self._slip_hist = [e for e in self._slip_hist if now - e[0] <= 2.5]
            h = self._slip_hist
            if len(h) >= 10 and now - h[0][0] >= 2.0 and h[-1][1] - h[0][1] >= 0.20:
                rs = [e[2] for e in h if e[2] is not None]
                if len(rs) >= 0.8 * len(h) and max(rs) - min(rs) < 0.04:
                    self.slips += 1
                    self.log("slip: odometry moved %.2f m but the camera range stayed %.2f m -> wiggle"
                             % (h[-1][1] - h[0][1], rs[-1]))
                    if self.target is not None and self.target.kind == "bottle":
                        self.target.ref.attempts = max(self.target.ref.attempts, 99)
                    self.target, self.path, self.dirty = None, [], True
                    self._slip_hist = []
                    self._wiggle = [(now + 0.5, (0.0, 1.0)), (now + 1.0, (0.0, -1.0)), (now + 1.5, (0.0, 1.0)),
                                    (now + 1.8, (0.0, 0.0))]
                    return self._wiggle[0][1]
        # v0.3.13 A3: plow swing after a hit
        if self._swing:
            cmd = self._swing_step(now)
            if cmd is not None:
                return cmd
        # recovery (anti-stuck) has priority
        if self.recover_until is not None:
            if now < self.recover_until[0]:
                return self.recover_until[1]
            self.recover_until = None
            self.dirty = True
        if self._stuck(now, pose):
            self.log("stuck -> %s" % ("turn toward open space (forward only)" if self.forward_only else "back off"))
            if self.target is not None and self.target.kind == "bottle":
                self.target.ref.attempts += 1
            self.target = None
            behind = (pose[0] - 0.12 * math.cos(pose[2]), pose[1] - 0.12 * math.sin(pose[2]))
            if not self.forward_only and self.f.pose_ok(behind[0], behind[1], pose[2]):
                cmd, dur = (-0.15, 0.0), 0.8
            else:
                # forward-only: turn toward the most open safe heading, then re-plan
                best = None
                for k in range(1, 12):
                    for sgn in (1, -1):
                        a = sgn * k * math.pi / 12
                        h = pose[2] + a
                        free = 0.0
                        while free < 0.4 and self.f.pose_ok(pose[0] + (free + 0.05) * math.cos(h),
                                                           pose[1] + (free + 0.05) * math.sin(h), h):
                            free += 0.05
                        if best is None or free > best[0] + 1e-9:
                            best = (free, a)
                a = best[1] if best else math.pi / 2
                cmd = self._pivot(pose, a)
                dur = abs(a) / max(0.1, self.w_max)
            if self.forward_only:
                cmd = (max(0.0, cmd[0]), cmd[1])
            self.recover_until = (now + dur, cmd)
            self.hist.clear()
            return cmd

        # replan on events or periodically
        if self.target is None or self.dirty or now - self.last_replan > self.replan_period:
            self._replan(now, pose, tl)

        if self.relative_charge:
            ch = self._charge_step(now, pose, dets)
            if ch is not None:
                self.hist.append((now, pose[0], pose[1], ch[0], pose[2]))
                return ch
        g = self._glance_step(now, pose, tl) if (self.glance or self.scan_mid) else None
        v, w = g if g is not None else self._follow(now, pose)
        if self.forward_only and v < 0:
            v = 0.0
        self.hist.append((now, pose[0], pose[1], v, pose[2]))
        return v, w

    # ---------------------------------------------------------------- helpers
    def _nudge(self, pose):
        """v0.3.7 (run 32: a red passed 10-15 cm beside the plow): a standing
        bottle 20-50 cm ahead and 8-20 cm to the side gets a small bend of the
        path through it, if both legs stay legal. Target and route unchanged."""
        x, y, yaw = pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        tref = self.target.ref if self.target.kind == "bottle" else None
        for b in self.sb.bottles:
            if b is tref or b.state not in ("upright", "expected") or getattr(b, "nudged", False):
                continue
            dx, dy = b.x - x, b.y - y
            fw, lat = c * dx + s_ * dy, -s_ * dx + c * dy
            if not (0.20 <= fw <= 0.50 and 0.08 <= abs(lat) <= 0.20):
                continue
            # rejoin the current path at least 30 cm past the bottle
            k = next((i for i, q in enumerate(self.path)
                      if c * (q[0] - x) + s_ * (q[1] - y) > fw + 0.30), None)
            if k is None:
                continue
            ex, ey = b.x + 0.06 * c, b.y + 0.06 * s_
            if not (self.f.segment_legal((x, y), (ex, ey)) and self.f.segment_legal((ex, ey), self.path[k])):
                continue
            b.nudged = True
            self.path = self._smooth_path(pose, [(x, y), (b.x, b.y), (ex, ey)] + list(self.path[k:]))
            self.log("nudge: bending the path through %s at (%.2f, %.2f), %.0f cm to the side"
                     % (b.color, b.x, b.y, 100 * abs(lat)))
            return

    def _edge_bottle(self, b):
        """Next to a line (the normal centre margin can't reach it) or inside an obstacle zone."""
        return self.f.clearance(b.x, b.y) < 0.03 or self.f.in_zone(b.x, b.y) is not None

    def _charge_step(self, now, pose, dets):
        """v0.3.11 relative charge. While the target (an edge bottle) is still
        seen 35-65 cm away, remember the camera's bearing and range to it
        (relative: ~2-3 cm, independent of the field pose error). Within 45 cm,
        turn to that bearing and drive straight range - plow_front + 4 cm by
        odometry (short, so odometry is good), then count it as a hit attempt."""
        x, y, yaw = pose
        t = self.target
        ch = self._charge
        if ch is not None:
            b = ch["ref"]
            if t is None or t.kind != "bottle" or t.ref is not b or b.state not in ("upright", "expected"):
                self._charge = None
                return None
            done = getattr(self, "_odo_total", 0.0) - ch["odo0"] if ch["aligned"] else 0.0
            if now - ch["t0"] > 4.0:
                self._charge = None
                if self.charge_confirm:
                    return self._charge_short(now, b, done, ch["dist"], "4 s limit")
                return None
            err = wrap(ch["heading"] - yaw)
            if not ch["aligned"]:
                if abs(err) < 0.06:
                    ch["aligned"], ch["odo0"] = True, getattr(self, "_odo_total", 0.0)
                    ch["prog"] = (now, 0.0)
                else:
                    return 0.0, math.copysign(min(self.w_max, self._turn_rate(abs(err))), err)
            nx, ny = x + 0.03 * math.cos(yaw), y + 0.03 * math.sin(yaw)
            need = self.zone_line_need if (self.zone_line_need and b.color == "green"
                                           and self.f.in_zone(b.x, b.y) is not None) else None
            line_ok = self._near_line_ok(nx, ny, 0.02, need=need)
            if done < ch["dist"] and not line_ok and done < 0.03:
                self._charge = None          # blocked right away: no hit, let the normal approach try
                b.charge_blocked = True
                return None
            # A4: no progress (pushing a fallen bottle / stuck) -> stop now, not after the watchdog
            if self.charge_stall_s and ch.get("prog"):
                if done - ch["prog"][1] >= 0.04:
                    ch["prog"] = (now, done)
                elif now - ch["prog"][0] > self.charge_stall_s:
                    self._charge = None
                    return self._charge_short(now, b, done, ch["dist"], "no progress")
            if done >= ch["dist"] or not line_ok:
                self._charge = None
                if self.charge_confirm and done < self.charge_min_frac * ch["dist"]:
                    return self._charge_short(now, b, done, ch["dist"], "line")
                self.sb.mark_hit(b, now)
                self.target, self.path, self.dirty = None, [], True
                self.log("relative charge done: %.2f m driven at %s bottle (%.2f, %.2f)" % (done, b.color, b.x, b.y))
                self._start_swing(now, pose)
                return 0.0, 0.0
            return 0.10, max(-self.w_max, min(self.w_max, 2.0 * err))
        if t is None or t.kind != "bottle" or not self._edge_bottle(t.ref) or getattr(t.ref, "charge_blocked", False):
            self._charge_meas = None
            return None
        b = t.ref
        best = None
        for d in dets:
            if d.get("color") != b.color:
                continue
            r = math.hypot(d["x"] - x, d["y"] - y)
            if 0.35 <= r <= 0.65 and math.hypot(d["x"] - b.x, d["y"] - b.y) < 0.30:
                if best is None or r < best[1]:
                    best = (d, r)
        if best is not None:
            d, r = best
            self._charge_meas = (now, yaw + wrap(math.atan2(d["y"] - y, d["x"] - x) - yaw), r,
                                 getattr(self, "_odo_total", 0.0), b)
        m = self._charge_meas
        if m is None or m[4] is not b or now - m[0] > 1.5:
            return None
        if math.hypot(b.x - x, b.y - y) > 0.45:
            return None
        dist = m[2] - self.plow_front + 0.04 - (getattr(self, "_odo_total", 0.0) - m[3])
        if dist <= 0.0:
            return None
        self._charge = {"ref": b, "heading": m[1], "dist": dist, "t0": now, "aligned": False, "odo0": 0.0}
        self.charges += 1
        self.log("relative charge at %s bottle: bearing %.0f deg, %.2f m to drive"
                 % (b.color, math.degrees(wrap(m[1] - yaw)), dist))
        return self._charge_step(now, pose, dets)

    def _charge_short(self, now, b, done, dist, why):
        """v0.3.13 A2: the charge stopped before the plow reached the bottle.
        Yellow (fixed spot, nearly always down): count it as a hit to be
        confirmed by the camera (still standing -> it may be hit again).
        Other colours: no hit; one attempt used; re-plan at once (A4)."""
        self.blocked_charges += 1
        b.charge_blocked = True
        self.target, self.path, self.dirty = None, [], True
        if b.color == "yellow":
            b.recheck = True
            self.sb.mark_hit(b, now)
            self.log("relative charge short (%s): %.2f of %.2f m at yellow (%.2f, %.2f) -> look again"
                     % (why, done, dist, b.x, b.y))
        else:
            b.attempts += 1
            self.log("relative charge short (%s): %.2f of %.2f m at %s (%.2f, %.2f) -> not a hit, next try"
                     % (why, done, dist, b.color, b.x, b.y))
        return 0.0, 0.0

    def _start_swing(self, now, pose):
        """v0.3.13 A3: after a hit, swing the plow left-right once so a fallen
        bottle caught in front slides off - only when the next leg goes on
        straight (a turn does the same job) and the sweep keeps off the lines."""
        if not self.swing:
            return
        x, y, yaw = pose
        nxt = self.target
        if nxt is not None:
            hd = math.atan2(nxt.y - y, nxt.x - x)
            if abs(wrap(hd - yaw)) > math.radians(35):
                return
        a = self.swing_rad
        if not all(self.f.pose_ok(x, y, yaw + s * a * k / 4.0) for s in (1, -1) for k in range(1, 5)):
            return
        w = min(self.w_max, 1.0)
        dt = a / w
        self._swing = [(now + dt, (0.0, w)), (now + 3 * dt, (0.0, -w)), (now + 4 * dt, (0.0, w))]
        self.swings += 1

    def _swing_step(self, now):
        while self._swing and now >= self._swing[0][0]:
            self._swing.pop(0)
        if not self._swing:
            self._swing = None
            return None
        return self._swing[0][1]

    def _keep_merged_target(self):
        """v0.3.13 C2: the target track was merged into another one (photo
        bottle + camera track): keep going for the survivor if red / yellow."""
        t = self.target
        if not self.keep_merged_target or t is None or t.kind != "bottle" or t.ref.state != "merged" \
                or t.color not in ("red", "yellow"):
            return
        best, bd = None, 0.25
        for b in self.sb.bottles:
            if b.color == t.color and b.state in ("upright", "expected"):
                d = math.hypot(b.x - t.x, b.y - t.y)
                if d < bd:
                    best, bd = b, d
        if best is None:
            return
        from .planner import Node
        nt = Node("bottle", best.x, best.y, self.pl.bottle_value(best), ref=best, color=best.color)
        self.route = [nt] + [n for n in self.route[1:] if not (n.kind == "bottle" and n.ref is best)]
        self.target = nt
        self.log("target merged: keeping %s at (%.2f, %.2f)" % (best.color, best.x, best.y))

    def _touched(self, b, pad=0.06):
        """True if the robot footprint (+pad for pose error) covered the bottle
        in the last 12 s."""
        f, bk, hw = self.f.fp
        for _, x, y, yaw in self._recent:
            dx, dy = b.x - x, b.y - y
            if dx * dx + dy * dy > 0.25:
                continue
            c, s_ = math.cos(yaw), math.sin(yaw)
            lx, ly = c * dx + s_ * dy, -s_ * dx + c * dy
            if -bk - pad <= lx <= f + pad and abs(ly) <= hw + pad:
                return True
        return False

    def _glance_gain(self, pose, h):
        """Unseen cells the camera would see at heading h but not at the current heading."""
        cov = self.pl.cov
        here = set(cov.view_cells((pose[0], pose[1], pose[2])))
        return sum(1 for k in cov.view_cells((pose[0], pose[1], h)) if not cov.seen[k] and k not in here)

    def _glance_step(self, now, pose, tl):
        """v0.3.3: while driving past unseen ground (typically along a wall),
        turn the camera 30-45 deg toward it for about a second, then let the
        path follower turn back. scan_mid adds one wider look at each
        mid-field point. Returns a command while a glance runs, else None."""
        x, y, yaw = pose
        gl = self._glance
        if gl is not None:
            err = wrap(gl["goal"] - yaw)
            if gl["hold"] is None and (abs(err) < 0.08 or now > gl["deadline"]):
                gl["hold"] = now + 0.25
            if gl["hold"] is not None:
                if now >= gl["hold"]:
                    self._glance = None
                    self._last_glance = now
                    if self.target is not None:      # fresh path from the new heading
                        if self.async_plan:
                            self.path_request = (self.target, pose)
                        else:
                            self.path = self._plan_path(pose, self.target) or self.path
                    return None
                return 0.0, 0.0
            w = math.copysign(min(self.w_max, self._turn_rate(abs(err))), err)
            if self._arc_safe(pose, 0.05, w):
                return 0.05, w
            sg = 1 if err > 0 else -1
            if all(self.f.pose_ok(x, y, yaw + sg * 0.1 * k) for k in range(int(abs(err) / 0.1) + 2)):
                return 0.0, w
            self._glance, self._last_glance = None, now      # no room: skip this glance
            return None
        if self.target is None or tl < 8.0 or self.sb.unseen_count() <= 0:
            return None
        if self.glance_after_s and self.run_time - tl < self.glance_after_s:
            return None     # v0.3.9: no glance right after the start (drive-then-turn at the start)
        if self.target.kind == "bottle" and math.hypot(self.target.x - x, self.target.y - y) < 0.45:
            return None     # never during a final approach
        if self.f.clearance(x, y) < 0.05:
            return None
        cands = []
        if self.scan_mid:
            for sp in self.scan_points:
                if not sp[2] and math.hypot(sp[0] - x, sp[1] - y) < 0.35:
                    sp[2] = True
                    cands = [math.radians(a) * sg for a in (45, 70, 100, 130) for sg in (1, -1)]
                    break
        if not cands:
            if not self.glance or now - self._last_glance < self.glance_gap:
                return None
            cands = [math.radians(a) * sg for a in (self.glance_deg - 10, self.glance_deg) for sg in (1, -1)]
        best = max(cands, key=lambda a: (self._glance_gain(pose, yaw + a), -abs(a)))
        gain = self._glance_gain(pose, yaw + best)
        if gain < self.glance_min_cells:
            if len(cands) > 4:
                self._last_glance = now
            return None
        self.glances += 1
        self._glance = {"goal": wrap(yaw + best), "hold": None,
                        "deadline": now + abs(best) / max(0.3, self.w_max) + 0.6}
        self.log("glance %+.0f deg at (%.2f, %.2f): %d unseen cells" % (math.degrees(best), x, y, gain))
        return self._glance_step(now, pose, tl)

    def _replan(self, now, pose, tl):
        if self.async_plan:
            # the ROS node runs plan_worker() in a background thread; the
            # control tick never waits for the solver
            since = getattr(self, "plan_pending_since", None)
            if since is None:
                self.plan_pending_since = since = now
            if now - since > 2.0 and self.target is None:
                # background planner has not picked anything up for 2 s
                # (thread dead or starved): plan right here instead
                self.log("planner thread silent %.1f s -> planning in the control tick" % (now - since))
                self.plan_request = None
                self.plan_pending_since = None
                self.async_plan = False     # degraded mode for the rest of the run
                self._apply_route(self._compute_route(pose, tl), now, pose)
                return
            self.plan_request = (now, pose, tl)
            self.last_replan = now
            self.dirty = False
            return
        self._apply_route(self._compute_route(pose, tl), now, pose)

    def _plan_time(self, tl):
        """Time the route may fill: keep a slack so the planned route really finishes."""
        return max(0.0, tl * (1.0 - self.plan_slack) - 1.0)

    def _compute_route(self, pose, tl):
        self.pl.endgame = bool(self.endgame_s) and tl < self.endgame_s
        self.pl.time_left = tl
        seed = list(self.route) if (self.state == "running" and self.route) else None
        route = self.pl.solve(pose, self._plan_time(tl), explore=True, budget_s=0.15, seed=seed)
        if route and self.on_the_way > 0:
            route = self.pl.insert_on_the_way(pose, route, self.on_the_way)
        if not route:
            # nothing fits the estimate: still go for the closest bottle instead
            # of spinning (the time estimate is conservative)
            cands = self.pl.build_nodes(pose, explore=True)
            if cands:
                route = [min(cands, key=lambda n: self.pl.travel(pose[:2], (n.x, n.y)))]
        return route

    def plan_worker(self, lock):
        """Call repeatedly from a background thread. Solves outside the lock,
        applies the result inside it."""
        lr = getattr(self, "leg_request", None)
        if lr is not None:
            self.leg_request = None
            nxt, start = lr
            path = self._plan_path(start, nxt)
            with lock:
                if self.next_leg is not None and self.next_leg[0] is nxt:
                    self.next_leg = (nxt, path)
            return True
        pr = getattr(self, "path_request", None)
        if pr is not None:
            self.path_request = None
            tgt, start = pr
            path = self._plan_path(start, tgt)
            with lock:
                if self.target is tgt and path:
                    self.path = path
            return True
        req = self.plan_request
        if req is None:
            return False
        self.plan_request = None
        self.plan_pending_since = None
        now, pose, tl = req
        t0 = time.time()
        route = self._compute_route(pose, tl)
        p0 = self.last_pose or pose
        path = self._plan_path(p0, route[0], route[1] if len(route) > 1 else None) if route else None
        through = self._through_candidate if route else None
        self.solve_ms = int(1000 * (time.time() - t0))
        with lock:
            if self.state == "running":
                self._apply_route(route, now, self.last_pose or pose, path, through)
        return True

    def _apply_route(self, route, now, pose, path=None, through=None):
        cur = self.target
        self.last_replan = now
        self.dirty = False
        if not route:
            self.route, self.target, self.path = [], None, []
            return
        new = route[0]
        if self.target_lock and cur is not None and cur.kind == "bottle" and not self._same(cur, new):
            live = ("upright", "expected") + (("missing",) if self.sb.missing_candidates else ()) \
                + (("fallen",) if self.sb.revisit_unconfirmed and getattr(cur.ref, "assumed", False) else ())
            if cur.ref.state in live and cur.ref.attempts < self.pl.max_attempts:
                keep = now - getattr(self, "last_switch", -99.0) < self.lock_min_s
                if not keep and new.kind == "bottle":
                    # switch only if the new target is clearly better per second
                    def rate(n):
                        t = self.pl.travel(pose[:2], (n.x, n.y)) + self.pl.turn(
                            pose[2], math.atan2(n.y - pose[1], n.x - pose[0])) + self.pl.hit_overhead
                        return n.value / max(0.3, t)
                    keep = rate(new) < (1.0 + self.lock_gain) * rate(cur)
                elif not keep:
                    keep = True          # never drop a live bottle for exploring
                if keep:
                    self.route = [cur] + [n for n in route if not self._same(n, cur)]
                    return
        # hysteresis: keep the current target unless the new plan is clearly better
        if cur is not None and not self._same(cur, new):
            if any(self._same(cur, n) for n in route[:3]) and self.path:
                return
        if self.target is None or not self._same(self.target, new):
            self.explore_phase = None
            self.next_leg = None
        if cur is None or not self._same(cur, new):
            self.last_switch = now
        self.route = route
        self.target = new
        # a path computed a moment ago is fine if its start is still close
        if path and math.hypot(path[0][0] - pose[0], path[0][1] - pose[1]) < 0.10:
            self.path = list(path)
            self.path_through = through
        elif self.async_plan:
            # never search in the control tick: start toward the target and let
            # the background planner deliver the real path a moment later
            self.path = []                  # turn toward it until the path arrives
            self.path_request = (new, pose)
        else:
            self.path = self._plan_path(pose, new, route[1] if len(route) > 1 else None) or []
            self.path_through = self._through_candidate

    @staticmethod
    def _same(a, b):
        if a.kind != b.kind:
            return False
        if a.kind == "bottle":
            return a.ref is b.ref
        return a.ref == b.ref

    def _in_plow(self, pose, b, half=None):
        """Bottle inside the plow band in front of the robot: counts as a hit,
        no need to line the robot centre up with the bottle (plow ~24 cm)."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = b.x - pose[0], b.y - pose[1]
        fx, ly = c * dx + s * dy, -s * dx + c * dy
        half = self.plow_half if half is None else half
        return -0.02 < fx < self.plow_front + 0.035 and abs(ly) < half

    def _plan_path(self, pose, node, nxt=None):
        """Path to node. For a bottle with a known next target, try one smooth
        curve that passes THROUGH the bottle (within 5 cm) and carries on to
        the next target, so the robot hits while passing instead of stopping
        and turning at every bottle."""
        self._through_candidate = None
        if self.corner_approach and node.kind == "bottle" and self.f.clearance(node.x, node.y) < 0.10:
            sp = self._straight_entry_path(pose, node)
            if sp:
                return sp
        p = self.pl.path_to(pose, node)
        if p and nxt is not None and node.kind == "bottle" and len(p) >= 2:
            p2 = self.pl.grid.path((node.x, node.y), (nxt.x, nxt.y))
            if p2 and len(p2) >= 2:
                comb = self._smooth_path(pose, list(p) + list(p2[1:]))
                dmin = min(math.hypot(q[0] - node.x, q[1] - node.y) for q in comb)
                if dmin < 0.05 and comb is not p:
                    self._through_candidate = nxt
                    return comb
        if p and len(p) >= 2:
            p = self._smooth_path(pose, p)
        if p and node.kind == "bottle" and len(p) >= 2:
            # drive 6 cm through the bottle so the bumper really hits it
            ax, ay = p[-2]
            bx, by = p[-1]
            d = math.hypot(bx - ax, by - ay) or 1.0
            ex, ey = bx + 0.06 * (bx - ax) / d, by + 0.06 * (by - ay) / d
            cx, cy, cr = self.f.circle
            if self.f.legal(ex, ey) and (self.circle_ortho or math.hypot(ex - cx, ey - cy) > cr + 0.15):
                p = p + [(ex, ey)]
        return p

    def _smooth_path(self, pose, pts):
        """Curvature-continuous path: start tangent to the current heading
        (so the robot curves away instead of pivoting), then cubic B-spline
        subdivision (C2 = no cusps, continuous curvature). Every smoothed piece
        is checked against the field; if smoothing would cut a corner too close
        to a line, use less smoothing, and finally the plain polyline."""
        x, y, yaw = pose[0], pose[1], pose[2]
        lead = None
        for d in (0.15, 0.10, 0.06):
            q = (x + d * math.cos(yaw), y + d * math.sin(yaw))
            if self.f.segment_legal((x, y), q) and self.f.segment_legal(q, pts[1] if len(pts) > 1 else pts[0]):
                lead = q
                break
        base = [pts[0]] + ([lead] if lead else []) + list(pts[1:])
        for iters in (4, 3, 2, 1):
            cur = base
            for _ in range(iters):
                cur = _bspline_step(cur)
            if all(self.f.segment_legal(a, b, step=0.01) for a, b in zip(cur, cur[1:])):
                return cur
        return pts

    def _straight_entry_path(self, pose, node, run=0.40):
        """v0.3.2 D: bottle close to lines / in a corner: finish with a straight
        run of `run` m so the camera keeps it in view almost to the plow and the
        odometry has no last-second turn. Only the centre must stay clear of the
        lines (whole-robot rule), with the current pose uncertainty as margin."""
        u = max(0.03, self.pose_uncertainty())
        to_b = math.atan2(node.y - pose[1], node.x - pose[0])
        best = None
        for k in range(24):
            a = k * math.pi / 12
            ex, ey = node.x + run * math.cos(a), node.y + run * math.sin(a)
            if not self.f.legal(ex, ey):
                continue
            if not all(self._near_line_ok(node.x + (run * j / 10) * math.cos(a),
                                          node.y + (run * j / 10) * math.sin(a), u) for j in range(3, 11)):
                continue
            # arrive heading toward the bottle: prefer entries on our side
            turn = abs(wrap((a + math.pi) - to_b))
            d = self.pl.travel(pose[:2], (ex, ey))
            if d == float("inf"):
                continue
            c = d + 0.6 * turn
            if best is None or c < best[0]:
                best = (c, ex, ey)
        if best is None:
            return None
        _, ex, ey = best
        if math.hypot(pose[0] - ex, pose[1] - ey) < 0.08:
            return [(ex, ey), (node.x, node.y)]
        p = self.pl.grid.path((pose[0], pose[1]), (ex, ey))
        if not p or len(p) < 2:
            return None
        p = self._smooth_path(pose, list(p[:-1]) + [(ex, ey)])
        return list(p) + [(node.x, node.y)]

    def _best_now(self, pose):
        """v0.3.9: from what is known right now, the bottle with the most
        points per second (travel + turn + hit), red bonus included when it
        would complete the six."""
        best, bv = None, 0.0
        reds_done = self.sb.reds_done_for_plan()
        for b in self.sb.targets():
            if b.attempts >= self.pl.max_attempts:
                continue
            t = self.pl.travel(pose[:2], (b.x, b.y))
            if t == float("inf"):
                continue
            t += self.pl.turn(pose[2], math.atan2(b.y - pose[1], b.x - pose[0])) + self.pl.hit_overhead
            v = self.pl.bottle_value(b)
            if b.color == "red" and reds_done + 1 >= self.sb.rules["counts"]["red"]:
                v += self.sb.rules["red_bonus"] * b.conf
            if v / max(0.3, t) > bv:
                best, bv = b, v / max(0.3, t)
        return best

    def _next_planned(self, pose):
        live = ("upright", "expected") + (("missing",) if self.sb.missing_candidates else ())
        for n in self.route:
            if n.kind == "bottle":
                if n.ref.state in live and n.ref.attempts < self.pl.max_attempts:
                    return n
            elif n.kind == "explore":
                return n
        return None

    def _nearest_candidate(self, pose):
        best, bd = None, 1e9
        cx, cy, cr = self.f.circle
        for b in self.sb.targets():
            if b.attempts >= self.pl.max_attempts:
                continue
            if self.drop_policy != "nearest" and math.hypot(b.x - cx, b.y - cy) < cr + self.pl.circle_keepout:
                continue      # same rule as the planner
            d = self.pl.travel(pose[:2], (b.x, b.y))
            if d < bd:
                best, bd = b, d
        return best if bd < float("inf") else None

    def pose_uncertainty(self):
        """Rough 1-sigma-ish position error (m): small right after a camera
        line fix, grows with distance driven; full margin when the line
        correction is off or has never fixed."""
        if getattr(self, "line_disabled", False) or self.line_fixes == 0:
            return self.f.seg_margin
        return min(self.f.seg_margin, 0.02 + 0.04 * getattr(self, "dist_since_fix", 0.0))

    def _near_line_ok(self, x, y, u, need=None):
        """Relaxed check for the last few cm to a bottle: the rules only call
        it out when the whole robot crosses, so the CENTRE just has to stay u
        away from every line (u = current pose uncertainty). need: explicit
        centre-to-line distance (v0.3.13 A7b, greens in a zone)."""
        if not (0.02 < x < self.f.W - 0.02 and 0.02 < y < self.f.H - 0.02):
            return False
        need = self.f.lhw + u if need is None else need
        for sx in self.f.segments.values():
            if seg_point_dist(x, y, *sx) < need:
                return False
        cx, cy, r = self.f.circle
        return math.hypot(x - cx, y - cy) > r + 0.05

    def _final_approach(self, pose):
        """Straight run at a bottle that the normal margin keeps us from
        reaching (bottle close to a line). None if not applicable."""
        t = self.target
        if not self.near_line_hits or t is None or t.kind != "bottle":
            return None
        x, y, yaw = pose
        d = math.hypot(t.x - x, t.y - y)
        if d > 0.35 or d < 0.02:
            return None
        if self.f.clearance(t.x, t.y) > 0:
            return None         # bottle not near a line: normal path does it
        if self.plow_reach and self._in_plow(pose, t.ref):
            return 0.08, 0.0    # already in the plow: nudge forward, the hit check counts it
        u = self.pose_uncertainty()
        hx, hy = (t.x - x) / d, (t.y - y) / d
        run = d + 0.06
        if self.plow_reach:
            # v0.3.10: the plow face only has to pass the bottle centre by ~4 cm;
            # the robot centre stays plow_front behind it (lines 15-20 cm short before)
            run = max(0.0, d - self.plow_front + 0.04)
        steps = int(run / 0.02) + 1
        if not all(self._near_line_ok(x + hx * 0.02 * k, y + hy * 0.02 * k, u) for k in range(steps + 1)):
            return None
        err = wrap(math.atan2(hy, hx) - yaw)
        if abs(err) > 0.6:
            return 0.0, math.copysign(self._turn_rate(abs(err)), err)
        return 0.10 * max(0.3, math.cos(err)), max(-self.w_max, min(self.w_max, 2.5 * err))

    def _follow(self, now, pose):
        x, y, yaw = pose
        fa = self._final_approach(pose)
        if fa is not None:
            return fa
        if self.target is not None and not self.path:
            err = wrap(math.atan2(self.target.y - y, self.target.x - x) - yaw)
            return 0.0, math.copysign(min(0.6, self._turn_rate(abs(err))), err) if abs(err) > 0.1 else 0.0
        if self.target is None and self.drop_policy == "best":
            nb = self._best_now(pose)
            if nb is not None:
                from .planner import Node
                self.target = Node("bottle", nb.x, nb.y, self.pl.bottle_value(nb), ref=nb, color=nb.color)
                self.route, self.last_switch = [self.target], now
                self.path = self._plan_path(pose, self.target) or []
                self.log("target dropped: best points/s now is %s at (%.2f, %.2f)" % (nb.color, nb.x, nb.y))
                return 0.0, 0.0
        if self.target is None and self.drop_policy == "route":
            # v0.3.9: the last plan still lists what comes next: take its next
            # live stop instead of the nearest bottle (the planner thread will
            # confirm or replace it a moment later)
            nxt = self._next_planned(pose)
            if nxt is not None:
                self.target, self.last_switch = nxt, now
                self.route = [n for n in self.route if n is nxt or self.route.index(n) > self.route.index(nxt)]
                self.path = self._plan_path(pose, nxt, self.route[1] if len(self.route) > 1 else None) or []
                self.log("target dropped: continuing with the planned next stop (%s at %.2f, %.2f)"
                         % (nxt.color or nxt.kind, nxt.x, nxt.y))
                return 0.0, 0.0
        if self.target is None:
            if self.no_spin:
                nb = self._nearest_candidate(pose)
                if nb is not None:
                    from .planner import Node
                    self.target = Node("bottle", nb.x, nb.y, self.pl.bottle_value(nb), ref=nb, color=nb.color)
                    self.route = [self.target]
                    self.last_switch = now
                    self.path = self._plan_path(pose, self.target) or []
                    self.nearest_fallbacks = getattr(self, "nearest_fallbacks", 0) + 1
                    self.log("no route: heading for the nearest bottle (%s at %.2f, %.2f)" % (nb.color, nb.x, nb.y))
                    return 0.0, 0.0
                # explore mode / nothing known: drive to the best nearby unseen
                # viewpoint (short, purposeful search) instead of spinning
                try:
                    ex = [n for n in self.pl.explore_nodes(pose) if n.value > 0]
                except Exception:
                    ex = []
                if ex:
                    def gain(n):
                        t = self.pl.travel(pose[:2], (n.x, n.y))
                        return n.value / (0.5 + t) if t < float("inf") else -1
                    n = max(ex, key=gain)
                    if gain(n) > 0:
                        self.target, self.route = n, [n]
                        self.explore_phase = None
                        self.last_switch = now
                        self.path = self._plan_path(pose, n) or []
                        self.log("no route: searching toward (%.2f, %.2f)" % (n.x, n.y))
                        return 0.0, 0.0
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
                if abs(err) < 0.10:
                    if isinstance(self.target.ref, int):
                        self.pl.lap[self.target.ref][3] = True
                    self.target = None
                    self.dirty = True
                    return 0.0, 0.0
                return self._pivot(pose, err)
        # drop waypoints already reached
        while len(self.path) > 1 and (
                math.hypot(self.path[0][0] - x, self.path[0][1] - y) < 0.06 or
                ((self.path[1][0] - self.path[0][0]) * (x - self.path[0][0]) +
                 (self.path[1][1] - self.path[0][1]) * (y - self.path[0][1])) > 0) \
                and self.f.segment_legal((x, y), self.path[1]):
            self.path.pop(0)
        # 1) smooth pure pursuit: carrot L ahead along the path, speed from the
        #    curvature, only if the predicted arc keeps every check clean
        cmd = self._smooth(pose)
        if cmd is not None:
            self.pivot_dir = None
            if len(self.path) == 1 and math.hypot(self.path[0][0] - x, self.path[0][1] - y) < 0.04:
                self.path = []
                if self.target.kind == "bottle":
                    self.dirty = True
            return cmd
        # 2) fallback: corner-to-corner tracking, never aiming past a corner
        gx, gy = self.path[0]
        err = wrap(math.atan2(gy - y, gx - x) - yaw)
        if abs(err) > 0.5:
            w = math.copysign(self._turn_rate(abs(err)), err)
            v = min(0.07, self.v_max * 0.4) if abs(err) < 1.6 else 0.0   # keep rolling through the turn
            if self.f.ir_safe and self.f.pivot_clearance(x, y) > 0:
                v = 0.0     # no reversing: never roll into a spot we cannot turn in
            if v and self._arc_safe(pose, v, w):
                return v, w
            return self._pivot(pose, err)
        self.pivot_dir = None
        v = self.v_max * max(0.25, math.cos(err) ** 2)
        w = max(-self.w_max, min(self.w_max, 3.0 * err))
        if not self._arc_safe(pose, v, w):
            # would brush a line: turn on the spot toward the waypoint, and if
            # already aligned, re-plan; if that keeps failing, back off.
            self.blocked = getattr(self, "blocked", 0) + 1
            if self.blocked == 3:
                if self.async_plan:
                    self.path_request = (self.target, pose)
                else:
                    self.path = self._plan_path(pose, self.target) or self.path
            if self.blocked > 10:
                self.blocked = 0
                self.dirty = True
                behind = (x - 0.10 * math.cos(yaw), y - 0.10 * math.sin(yaw))
                if not self.forward_only and self.f.pose_ok(behind[0], behind[1], yaw):
                    self.recover_until = (now + 0.5, (-0.12, 0.0))
                    return -0.12, 0.0
            if abs(err) > 0.05:
                return self._pivot(pose, err)
            return 0.0, 0.0
        self.blocked = 0
        if len(self.path) == 1 and math.hypot(gx - x, gy - y) < 0.03:
            self.path = []
            if self.target.kind == "bottle":
                self.dirty = True
        return v, w

    def _smooth(self, pose, L=0.20, a_lat=0.5):
        x, y, yaw = pose
        rem, px, py = L, x, y
        cx, cy = self.path[-1]
        for qx, qy in self.path:
            d = math.hypot(qx - px, qy - py)
            if d >= rem:
                cx, cy = px + (qx - px) * rem / d, py + (qy - py) * rem / d
                break
            rem -= d
            px, py = qx, qy
        dist = math.hypot(cx - x, cy - y)
        if dist < 0.02:
            return None
        alpha = wrap(math.atan2(cy - y, cx - x) - yaw)
        if abs(alpha) > 1.1:
            return None
        k = 2.0 * math.sin(alpha) / max(dist, 0.08)
        v = self.v_max if abs(k) < 1e-3 else min(self.v_max, math.sqrt(a_lat / abs(k)))
        v = max(0.05, v)
        w = v * k
        if abs(w) > self.w_max:
            w = math.copysign(self.w_max, w)
            v = max(0.04, self.w_max / abs(k))
        if not self._arc_safe(pose, v, w, horizon=0.6, n=12):
            return None
        if self.cruise_v > self.v_max and v >= self.v_max - 1e-6:
            vc = self._cruise_speed(pose, alpha)
            if vc > v and self._arc_safe(pose, vc, vc * k, horizon=0.6, n=12):
                self.cruise_ticks += 1
                return vc, vc * k
        return v, w

    def _cruise_speed(self, pose, alpha):
        """v0.3.14-speed cruise: above v_max only on a long straight, far from lines,
        with the end of the path (target/turn) far enough to ramp back down.
        Returns the allowed speed (<= v_max means no cruise)."""
        x, y, yaw = pose
        if abs(alpha) > 0.12 or self.f.clearance(x, y) < self.cruise_clear + self.pose_uncertainty():
            return 0.0
        # straight run left: path length until the first bend > 15 deg, or the end
        run, px, py, hd = 0.0, x, y, yaw
        for qx, qy in self.path:
            d = math.hypot(qx - px, qy - py)
            if d < 1e-3:
                continue
            h = math.atan2(qy - py, qx - px)
            if abs(wrap(h - hd)) > 0.26:
                break
            # every 10 cm of the straight must also keep clear of lines
            n = int(d / 0.10)
            if any(self.f.clearance(px + (qx - px) * i / max(n, 1), py + (qy - py) * i / max(n, 1))
                   < self.cruise_clear for i in range(1, n + 1)):
                break
            run += d
            px, py, hd = qx, qy, h
        room = run - self.cruise_slow     # back to v_max this far before the bend/target
        if room <= 0:
            return 0.0
        return min(self.cruise_v, math.sqrt(self.v_max ** 2 + 2 * self.cruise_decel * room))

    def _arc_safe(self, pose, v, w, horizon=0.5, n=10):
        x, y, yaw = pose
        dt = horizon / n
        for _ in range(n):
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw += w * dt
            if not self.f.pose_ok(x, y, yaw):
                return False
        return True

    def _retrace_step(self, pose, v_rev=0.10):
        """Drive backwards along the remembered entry path."""
        x, y, yaw = pose
        while self.retrace and math.hypot(self.retrace[0][0] - x, self.retrace[0][1] - y) < 0.05:
            self.retrace.pop(0)
        if not self.retrace or not self.f.in_zone(x, y) and len(self.retrace) <= 1:
            self.retrace, self.zone_trail = None, []
            self.dirty = True
            return None
        gx, gy = self.retrace[0]
        back = yaw + math.pi                  # direction of motion when reversing
        err = wrap(math.atan2(gy - y, gx - x) - back)
        if abs(err) > 1.2:                    # trail not behind us any more: give up
            self.retrace = None
            self.dirty = True
            return None
        return -v_rev * max(0.4, math.cos(err)), max(-self.w_max, min(self.w_max, 2.0 * err))

    def _pivot(self, pose, err):
        """Turn on the spot toward err. The direction is checked over its whole
        sweep (IR sensors must stay off the lines) and then kept until the turn
        is done, so the robot never flip-flops. If neither direction is clear,
        fall back to the best safe forward arc (no reversing: Guard)."""
        x, y, yaw = pose
        pref = 1 if err >= 0 else -1
        d = getattr(self, "pivot_dir", None)
        order = (d, -d) if d else (pref, -pref)
        for sgn in order:
            span = abs(err) if sgn == pref else 2 * math.pi - abs(err)
            n = int(span / 0.1) + 1
            if all(self.f.pose_ok(x, y, yaw + sgn * 0.1 * k) for k in range(n + 1)):
                self.pivot_dir = sgn
                return 0.0, sgn * self._turn_rate(span)
        self.pivot_dir = None
        if not self.forward_only and self.reverse_turns:
            # no room to turn: back up a little (camera can't see behind, so
            # short and only over ground the centre may legally cover)
            u = self.pose_uncertainty()
            if all(self._near_line_ok(x - 0.02 * k * math.cos(yaw), y - 0.02 * k * math.sin(yaw), u)
                   for k in range(1, 7)):
                now = getattr(self, "_now", 0.0)
                self.recover_until = (now + 1.0, (-0.10, 0.0))
                self.log("reverse 10 cm: no room to turn")
                return -0.10, 0.0
        return self._best_arc(pose)

    def _turn_rate(self, remaining, coast_tau=0.135, w_min=None):
        """Pivot speed that lets the robot coast to the target heading:
        measured coast after a stop is ~0.135 s x w, so command
        w <= remaining / (coast_tau + 0.15) and never above w_max."""
        w_min = self.turn_w_min if w_min is None else w_min
        return max(w_min, min(self.w_max, remaining / (coast_tau + 0.15)))

    def _best_arc(self, pose):
        """Small dynamic-window search over forward arcs that stay legal."""
        x, y, yaw = pose
        gx, gy = self.path[0] if self.path else (self.target.x, self.target.y)
        best, bs = (0.0, 0.0), -1e9
        for v in (0.04, 0.08, 0.12):
            for wf in (-1.0, -0.6, -0.3, 0.0, 0.3, 0.6, 1.0):
                w = wf * self.w_max
                if not self._arc_safe(pose, v, w, horizon=0.8, n=16):
                    continue
                t = 0.8
                if abs(w) > 1e-6:
                    nx = x + v / w * (math.sin(yaw + w * t) - math.sin(yaw))
                    ny = y - v / w * (math.cos(yaw + w * t) - math.cos(yaw))
                else:
                    nx, ny = x + v * t * math.cos(yaw), y + v * t * math.sin(yaw)
                nyaw = yaw + w * t
                err = abs(wrap(math.atan2(gy - ny, gx - nx) - nyaw))
                sc = -err - 1.5 * math.hypot(gx - nx, gy - ny) + 2.0 * min(0.1, self.f.clearance(nx, ny))
                if self.f.ir_safe:
                    sc += 6.0 * min(0.05, self.f.pivot_clearance(nx, ny))
                if sc > bs:
                    best, bs = (v, w), sc
        if best == (0.0, 0.0):
            best = self._margin_exit(pose)
        return best

    def _margin_exit(self, pose):
        """The robot is already inside the safety margin of a line (drift,
        correction jump), so every strict check fails and it would sit still.
        Creep along the arc that never touches a line and gains the most
        clearance."""
        x, y, yaw = pose
        c0 = self.f.clearance(x, y)
        best, bs = (0.0, 0.0), 0.005
        for v in (0.05, 0.08):
            for wf in (-1.0, -0.6, -0.3, 0.0, 0.3, 0.6, 1.0):
                w = wf * min(self.w_max, 1.0)
                px, py, ph, ok = x, y, yaw, True
                for _ in range(10):
                    px += v * math.cos(ph) * 0.06
                    py += v * math.sin(ph) * 0.06
                    ph += w * 0.06
                    if self.f.footprint_out(px, py, ph) is not None or self.f.clearance(px, py) < c0 - 0.005:
                        ok = False
                        break
                if ok and self.f.clearance(px, py) - c0 > bs:
                    best, bs = (v, w), self.f.clearance(px, py) - c0
        if best == (0.0, 0.0):
            for wf in (1.0, -1.0):      # turning in place without touching a line
                if all(self.f.footprint_out(x, y, yaw + wf * 0.1 * k) is None for k in range(1, 6)):
                    return 0.0, wf * 0.5
        return best

    def _stuck(self, now, pose):
        h = [e for e in self.hist if now - e[0] <= self.stuck_time]
        self.hist = h
        if not h or now - h[0][0] < self.stuck_time * 0.95:
            return False
        moved = max(math.hypot(e[1] - pose[0], e[2] - pose[1]) for e in h)
        if moved >= 0.03:
            return False
        # pivoting on purpose is fine; dithering in place is not
        yaws = [e[4] for e in h]
        net = abs(wrap(yaws[-1] - yaws[0]))
        return net < 1.0 or max(abs(e[3]) for e in h) > 0.05

    def status(self, now=None):
        d = self.sb.summary()
        d.update({"state": self.state, "mode": self.mode,
                  "pose": None if self.last_pose is None else [round(v, 3) for v in self.last_pose],
                  "corr": [round(self.corr[0], 3), round(self.corr[1], 3), round(math.degrees(self.corr[2]), 2)],
                  "line_fixes": self.line_fixes, "line_disabled": getattr(self, "line_disabled", False),
                  "solve_ms": self.solve_ms, "tracks": len(self.sb.bottles),
                  "watchdog_escapes": getattr(self, "wd_count", 0), "glances": self.glances, "time_cap_drops": getattr(self, "time_cap_drops", 0),
                  "time_left": None if (self.t0 is None or now is None) else round(self.time_left(now), 1),
                  "target": None if self.target is None else {
                      "kind": self.target.kind, "x": round(self.target.x, 3), "y": round(self.target.y, 3),
                      "color": self.target.color},
                  "route": [[n.kind, n.color, round(n.x, 3), round(n.y, 3)] for n in self.route],
                  "path": [[round(p[0], 3), round(p[1], 3)] for p in self.path],
                  "bottles": [b.as_dict() for b in self.sb.bottles]})
        return d
