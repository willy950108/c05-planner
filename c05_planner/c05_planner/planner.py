"""Route planner shared by both modes.

Every replan solves a small orienteering problem: start at the robot pose,
visit a subset of nodes (bottles + exploration viewpoints) in an order that
maximises expected points inside the remaining time.
"""
import math
import random
import time

from .grid import Grid


class Camera:
    """Ground footprint of the D435i at 23 cm, 14.2 deg down (assumed at the
    front centre of the robot)."""

    def __init__(self, offset=0.06, near=0.33, far=1.00, half_fov_deg=34.5,
                 reliable_near=0.40, reliable_far=0.90, reliable_half_deg=28.0):
        self.offset = offset
        self.near, self.far = near, far
        self.half = math.radians(half_fov_deg)
        self.rn, self.rf = reliable_near, reliable_far
        self.rhalf = math.radians(reliable_half_deg)

    def _rel(self, pose, x, y):
        cx = pose[0] + self.offset * math.cos(pose[2])
        cy = pose[1] + self.offset * math.sin(pose[2])
        dx, dy = x - cx, y - cy
        r = math.hypot(dx, dy)
        a = math.atan2(dy, dx) - pose[2]
        a = (a + math.pi) % (2 * math.pi) - math.pi
        return r, a

    def sees(self, pose, x, y):
        r, a = self._rel(pose, x, y)
        return self.near <= r <= self.far and abs(a) <= self.half

    def reliable(self, pose, x, y):
        r, a = self._rel(pose, x, y)
        return self.rn <= r <= self.rf and abs(a) <= self.rhalf


class Coverage:
    """Which parts of the field the camera has already looked at (flat 10 cm grid)."""

    def __init__(self, field, cam, res=0.10):
        self.f, self.cam, self.res = field, cam, res
        self.nx = int(math.ceil(field.W / res))
        self.ny = int(math.ceil(field.H / res))
        self.xy = [((i + 0.5) * res, (j + 0.5) * res)
                   for i in range(self.nx) for j in range(self.ny)]
        self.seen = [False] * len(self.xy)
        self._view_cache = {}

    def view_cells(self, pose):
        key = (round(pose[0], 2), round(pose[1], 2), round(pose[2], 2))
        c = self._view_cache.get(key)
        if c is None:
            R = self.cam.rf + self.cam.offset + self.res
            c = [k for k, (x, y) in enumerate(self.xy)
                 if abs(x - pose[0]) < R and abs(y - pose[1]) < R
                 and self.cam.reliable(pose, x, y)]
            if len(self._view_cache) < 5000:
                self._view_cache[key] = c
        return c

    def mark(self, pose):
        R = self.cam.rf + self.cam.offset + self.res
        for k, (x, y) in enumerate(self.xy):
            if not self.seen[k] and abs(x - pose[0]) < R and abs(y - pose[1]) < R \
                    and self.cam.reliable(pose, x, y):
                self.seen[k] = True

    def unseen_in_view(self, pose):
        s = self.seen
        return sum(1 for k in self.view_cells(pose) if not s[k])

    def total_unseen(self):
        return self.seen.count(False)

    def quadrant(self, k):
        x, y = self.xy[k]
        return (0 if x < self.f.W / 2 else 1) + (0 if y < self.f.H / 2 else 2)

    def weighted(self, cells, bonus, thresh=0.30):
        """v0.3.13 B1: unseen cells in a quarter of the field that is still
        mostly unseen count (1 + bonus) times (drives the search to new areas)."""
        if not bonus:
            return float(len(cells))
        tot, seen = [0] * 4, [0] * 4
        for k, s in enumerate(self.seen):
            q = self.quadrant(k)
            tot[q] += 1
            seen[q] += 1 if s else 0
        new = [tot[q] and seen[q] / float(tot[q]) < thresh for q in range(4)]
        return sum((1.0 + bonus) if new[self.quadrant(k)] else 1.0 for k in cells)


class Node:
    __slots__ = ("kind", "x", "y", "yaw", "value", "ref", "color", "cells")

    def __init__(self, kind, x, y, value, ref=None, yaw=None, color=None):
        self.kind, self.x, self.y, self.value = kind, x, y, value
        self.ref, self.yaw, self.color = ref, yaw, color
        self.cells = None


class Planner:
    def __init__(self, field, scoreboard, cam=None, v=0.20, w=1.8,
                 hit_overhead=0.4, grid_res=0.03, explore_discount=0.6,
                 max_attempts=2, seed=1, yellow_bonus=8.0):
        self.f = field
        self.sb = scoreboard
        self.cam = cam or Camera()
        self.grid = Grid(field, grid_res)
        self.cov = Coverage(field, self.cam)
        self.v, self.w = v, w
        self.hit_overhead = hit_overhead
        self.explore_discount = explore_discount
        self.max_attempts = max_attempts
        self.yellow_bonus = yellow_bonus
        self.circle_keepout = 0.20   # bottles closer than r+0.20 to the circle centre are skipped
        self.rng = random.Random(seed)
        self.viewpoints = self._make_viewpoints()
        self.last_route = []
        # v0.3.13 (runs 46-55 review, user decisions 12-11); 0 / False = v0.3.12 behaviour
        self.sixth_red_boost = 10.0   # A1: 5 reds down -> the 6th red is worth this much more
        self.red_frac = 0.85          # C4: every red of the route must be done within this share of the time
        self.green_zone_s = 6.0       # A6/A7: s to get in and out of an obstacle zone for a green
        self.green_first_r = 0.30     # A5: a red this close to a planned green is hit after the green
        self.unvisited_bonus = 1.0    # B1: unseen cells in a mostly unseen quarter count (1 + this)
        self.route_commit = 0.25      # C1: a new route must be this much better to replace the current one
        self.endgame_red_any = True   # A8: last seconds: any red that fits in time may be planned
        self.endgame_skip_edge_blue = True   # A8: last seconds: no blues next to a line

    # ---------- candidate exploration viewpoints ----------
    def _make_viewpoints(self, step=0.30):
        vps = []
        y = 0.15
        while y < self.f.H:
            x = 0.15
            while x < self.f.W:
                if self.f.clearance(x, y) > 0.02:
                    for k in range(8):
                        vps.append((x, y, k * math.pi / 4))
                x += step
            y += step
        for z in self.f.zones:
            vx, vy, vyaw = z["view"]
            if self.f.legal(vx, vy):
                vps.append((vx, vy, math.radians(vyaw)))
        return vps

    # ---------- Mode A: systematic sweep lap ----------
    def set_lap(self, start_name):
        first, direction = self.f.lap_entry.get(start_name, [0, 1])
        if start_name == "right" and getattr(self, "lap_right_up", False):
            first, direction = 5, 1      # v0.3.4: from the right start sweep up the right side first
        n = len(self.f.lap)
        order = [(first + direction * k) % n for k in range(n)]
        self.lap = []
        for i in order:
            x, y, yaw = self.f.lap[i]
            if self.f.legal(x, y):
                self.lap.append([x, y, None if yaw is None else math.radians(yaw), False])
        self.lap_pos = 0

    def _lap_view_cells(self, k):
        """Cells seen when arriving at lap point k (heading from the previous point)."""
        x, y, yaw, _ = self.lap[k]
        if yaw is None:
            px, py = (self.lap[k - 1][0], self.lap[k - 1][1]) if k > 0 else (x, y + 0.01)
            yaw = math.atan2(y - py, x - px)
            # we also look ahead toward the next point when leaving
            nx, ny = self.lap[(k + 1) % len(self.lap)][:2]
            yaw2 = math.atan2(ny - y, nx - x)
            return set(self.cov.view_cells((x, y, yaw))) | set(self.cov.view_cells((x, y, yaw2)))
        return set(self.cov.view_cells((x, y, yaw)))

    def update_lap(self, pose):
        if not hasattr(self, "lap"):
            self.set_lap("left")
        for k, wp in enumerate(self.lap):
            if wp[3]:
                continue
            if wp[2] is None and math.hypot(wp[0] - pose[0], wp[1] - pose[1]) < 0.15:
                wp[3] = True
            cells = self._lap_view_cells(k)
            if cells and sum(1 for c in cells if not self.cov.seen[c]) < 0.25 * len(cells):
                wp[3] = True
        while self.lap_pos < len(self.lap) and self.lap[self.lap_pos][3]:
            self.lap_pos += 1

    def _straight_out(self, b):
        """True if after hitting b the robot can keep driving straight to a
        spot where it can turn (approach from the freest side)."""
        for k in range(16):
            a = k * math.pi / 8
            ok = True
            for d in [i * 0.03 for i in range(1, 12)]:
                x, y = b.x + d * math.cos(a), b.y + d * math.sin(a)
                if not self.f.pose_ok(x, y, a):
                    ok = False
                    break
                if self.f.pivot_clearance(x, y) > 0:
                    break
            else:
                ok = False
            if ok:
                # and the opposite side must be reachable for the approach
                bx, by = b.x - 0.15 * math.cos(a), b.y - 0.15 * math.sin(a)
                if self.f.legal(bx, by):
                    return True
        return False

    def explore_nodes(self, pose, k=2):
        unseen_bottles = self.sb.unseen_count()
        total_unseen = self.cov.total_unseen()
        if unseen_bottles <= 0 or total_unseen == 0:
            return []
        self.update_lap(pose)
        self._per_cell = self.explore_discount * 1.7 * unseen_bottles / float(total_unseen)
        if getattr(self, "red_hunt", 0) and getattr(self, "time_left", 99.0) >= 15.0:
            # v0.3.4: 5 reds down and the last one never seen -> unseen ground is
            # worth the 6th red plus the all-red bonus
            rc = self.sb.rules["counts"]["red"]
            reds_known = sum(1 for b in self.sb.bottles if b.color == "red" and b.source != "prior"
                             and b.state in ("upright", "expected", "hit_pending", "fallen"))
            if self.sb.reds_done_for_plan() >= rc - 1 and reds_known < rc:
                self._per_cell += self.red_hunt * (rc - reds_known) / float(total_unseen)
        out = []
        for idx in range(self.lap_pos, len(self.lap)):
            x, y, yaw, done = self.lap[idx]
            if done:
                continue
            nd = Node("explore", x, y, 0.0, yaw=yaw)
            nd.cells = [c for c in self._lap_view_cells(idx) if not self.cov.seen[c]]
            nd.value = self._per_cell * self.cov.weighted(nd.cells, self.unvisited_bonus)
            nd.ref = idx
            out.append(nd)
            if len(out) >= k:
                break
        if not out:
            out = self._free_explore(pose, k)
        return out

    def _free_explore(self, pose, k):
        """Lap finished but bottles are still unaccounted for: go to the
        nearest region with the most unseen ground (value per second)."""
        scored = []
        for vp in self.viewpoints:
            n = self.cov.unseen_in_view(vp)
            if n >= 3:
                t = math.hypot(vp[0] - pose[0], vp[1] - pose[1]) / self.v + 1.5
                scored.append((n / t, n, vp))
        scored.sort(reverse=True)
        out = []
        for _, n, vp in scored:
            if any(math.hypot(vp[0] - o.x, vp[1] - o.y) < 0.35 for o in out):
                continue
            nd = Node("explore", vp[0], vp[1], 0.0, yaw=None)
            nd.cells = [c for c in self.cov.view_cells(vp) if not self.cov.seen[c]]
            nd.value = self._per_cell * self.cov.weighted(nd.cells, self.unvisited_bonus)
            nd.ref = ("free", vp)
            out.append(nd)
            if len(out) >= k:
                break
        return out

    # ---------- cost model ----------
    def travel(self, a, b):
        return self.grid.distance(a, b) / self.v

    def turn(self, h0, h1):
        """Measured through the Guard: ~0.13 s lag each way, so a real turn
        costs angle / w plus ~0.25 s; small heading changes are absorbed by
        the smooth path for free."""
        d = abs((h1 - h0 + math.pi) % (2 * math.pi) - math.pi)
        if d < 0.35:
            return 0.0
        return d / self.w + 0.30

    def bottle_value(self, b):
        return self.sb.value(b.color) * b.conf

    def route_value(self, nodes):
        val = sum(n.value for n in nodes if n.kind != "explore")
        cells = set()
        for n in nodes:
            if n.kind == "explore":
                cells.update(n.cells)
        if cells:
            val += self._per_cell * self.cov.weighted(cells, self.unvisited_bonus)
        reds = sum(1 for n in nodes if n.kind == "bottle" and n.color == "red")
        reds_done = self.sb.reds_done_for_plan()
        if reds and reds_done + reds >= self.sb.rules["counts"]["red"]:
            val += self.sb.rules["red_bonus"] * min(
                [n.ref.conf for n in nodes if n.kind == "bottle" and n.color == "red"] + [1.0])
        return val

    def route_time(self, pose, nodes, D=None):
        t = 0.0
        px, py, h = pose
        prev = None
        for idx, n in enumerate(nodes):
            d = D[(prev, idx)] if D is not None else self.travel((px, py), (n.x, n.y))
            hh = math.atan2(n.y - py, n.x - px) if (n.x, n.y) != (px, py) else h
            t += d + self.turn(h, hh)
            h = hh
            if n.kind == "explore" and n.yaw is not None:
                t += self.turn(h, n.yaw) + 0.3
                h = n.yaw
            else:
                t += self.hit_overhead + self.zone_time(n)
            px, py, prev = n.x, n.y, idx
        return t

    def zone_time(self, n):
        """v0.3.13 A7: a green inside an obstacle zone costs the way in and out."""
        if self.green_zone_s and n.kind == "bottle" and n.color == "green" \
                and self.f.in_zone(n.x, n.y) is not None:
            return self.green_zone_s
        return 0.0

    # ---------- solver ----------
    def build_nodes(self, pose, explore=True):
        nodes = []
        # v0.3.2 E: last seconds -> nothing farther than endgame_dist, except reds
        # when every remaining red is in reach of the all-red bonus
        endgame = getattr(self, "endgame", False)
        if endgame:
            reds_done = self.sb.reds_done_for_plan()
            reds_live = sum(1 for b in self.sb.targets() if b.color == "red" and b.attempts < self.max_attempts)
            bonus_open = reds_done + reds_live >= self.sb.rules["counts"]["red"]
        rc = self.sb.rules["counts"]["red"]
        last_red = self.sixth_red_boost and self.sb.reds_done_for_plan() >= rc - 1
        for b in self.sb.targets():
            if b.attempts >= self.max_attempts:
                continue
            if endgame and self.grid.distance(pose[:2], (b.x, b.y)) > getattr(self, "endgame_dist", 1.5) \
                    and not (b.color == "red" and (bonus_open or self.endgame_red_any)):
                continue
            if endgame and self.endgame_skip_edge_blue and b.color == "blue" and self.f.clearance(b.x, b.y) < 0.03:
                continue     # v0.3.13 A8: no line-side blues in the last seconds
            cx, cy, cr = self.f.circle
            if math.hypot(b.x - cx, b.y - cy) < cr + self.circle_keepout:
                continue   # hitting it would push the robot toward the centre circle
            if self.f.ir_safe and self.f.pivot_clearance(b.x, b.y) < 0 \
                    and not self._straight_out(b):
                continue   # could hit it but not turn round afterwards (no reversing)
            val = self.bottle_value(b)
            if b.color == "yellow":
                val += self.yellow_bonus     # team rule: both yellows always in the plan
            if b.color == "red" and last_red:
                val += self.sixth_red_boost  # v0.3.13 A1: the 6th red (2 + 3 bonus) first
            nodes.append(Node("bottle", b.x, b.y, val, ref=b, color=b.color))
        if explore:
            ex = self.explore_nodes(pose)
            if endgame:
                ex = [n for n in ex if math.hypot(n.x - pose[0], n.y - pose[1]) <= getattr(self, "endgame_dist", 1.5)]
            nodes += ex
        return nodes

    def insert_on_the_way(self, pose, route, max_extra=1.0):
        """v0.3.4: put known bottles that cost at most max_extra seconds more
        between two route stops (cheap blues next to the path)."""
        if not route:
            return route
        inroute = set(id(n.ref) for n in route if n.kind == "bottle")
        cands = [b for b in self.sb.targets() if id(b) not in inroute and b.attempts < self.max_attempts
                 and b.state in ("upright", "expected")]
        if not cands:
            return route
        cx, cy, cr = self.f.circle
        out = list(route)
        for b in cands:
            if math.hypot(b.x - cx, b.y - cy) < cr + self.circle_keepout:
                continue
            best = None
            prev = (pose[0], pose[1], pose[2])
            for i, n in enumerate(out):
                a = prev[:2]
                h_in = prev[2]
                h_ab = math.atan2(n.y - a[1], n.x - a[0])
                base = self.travel(a, (n.x, n.y)) + self.turn(h_in, h_ab)
                h_ac = math.atan2(b.y - a[1], b.x - a[0])
                h_cb = math.atan2(n.y - b.y, n.x - b.x)
                via = self.travel(a, (b.x, b.y)) + self.travel((b.x, b.y), (n.x, n.y)) \
                    + self.turn(h_in, h_ac) + self.turn(h_ac, h_cb) + self.hit_overhead
                extra = via - base
                if extra <= max_extra and (best is None or extra < best[0]):
                    best = (extra, i)
                prev = (n.x, n.y, h_ab)
                if i >= 3:
                    break        # only the next few legs: later ones get re-planned anyway
            if best is not None:
                out.insert(best[1], Node("bottle", b.x, b.y, self.bottle_value(b), ref=b, color=b.color))
                inroute.add(id(b))
        return out

    def solve(self, pose, time_left, explore=True, budget_s=0.25, max_bottles=14, seed=None):
        """seed: the route being driven now (v0.3.13 C1). It is kept, with new
        bottles inserted, unless a new order is route_commit better."""
        nodes = self.build_nodes(pose, explore)
        # cap the problem size: keep the most promising bottles (value / distance)
        bn = [n for n in nodes if n.kind == "bottle"]
        if len(bn) > max_bottles:
            bn.sort(key=lambda n: -n.value / (0.3 + math.hypot(n.x - pose[0], n.y - pose[1])))
            nodes = bn[:max_bottles] + [n for n in nodes if n.kind != "bottle"]
        if not nodes:
            return []
        # pairwise travel times (cached Dijkstra per source cell)
        n = len(nodes)
        D = {}
        for j in range(n):
            D[(None, j)] = self.travel(pose[:2], (nodes[j].x, nodes[j].y))
        for i in range(n):
            for j in range(n):
                if i != j:
                    D[(i, j)] = self.travel((nodes[i].x, nodes[i].y), (nodes[j].x, nodes[j].y))
        reachable = [i for i in range(n) if D[(None, i)] < float("inf")]

        def rt(seq, red_t=None):
            t = 0.0
            px, py, h = pose
            prev = None
            for i in seq:
                nd = nodes[i]
                hh = math.atan2(nd.y - py, nd.x - px)
                t += D[(prev, i)] + self.turn(h, hh)
                h = hh
                if nd.kind == "explore" and nd.yaw is not None:
                    t += self.turn(h, nd.yaw) + 0.3
                    h = nd.yaw
                else:
                    t += self.hit_overhead + self.zone_time(nd)
                if red_t is not None and nd.kind == "bottle" and nd.color == "red":
                    red_t[0] = t
                px, py, prev = nd.x, nd.y, i
            return t

        greens = [i for i in range(n) if nodes[i].kind == "bottle" and nodes[i].color == "green"]
        after_green = {}     # A5: red index -> green index it must follow
        if self.green_first_r:
            for i in range(n):
                if nodes[i].kind == "bottle" and nodes[i].color == "red":
                    for g in greens:
                        if math.hypot(nodes[i].x - nodes[g].x, nodes[i].y - nodes[g].y) < self.green_first_r:
                            after_green[i] = g

        def ok(seq):
            """Fits the time; v0.3.13: reds not at the very end (C4), a red next
            to a planned green comes after that green (A5)."""
            rr = [0.0]
            if rt(seq, rr) > time_left:
                return False
            if self.red_frac and time_left > 15.0 and rr[0] > self.red_frac * time_left:
                return False
            if after_green:
                pos = {i: k for k, i in enumerate(seq)}
                for r, g in after_green.items():
                    if r in pos and g in pos and pos[r] < pos[g]:
                        return False
            return True

        def rv(seq):
            return self.route_value([nodes[i] for i in seq])

        def greedy(noise=0.0):
            seq = []
            left = set(reachable)
            while True:
                best, bscore, bpos = None, 0.0, None
                base_t = rt(seq)
                base_v = rv(seq)
                for i in left:
                    for pos in range(len(seq) + 1):
                        s2 = seq[:pos] + [i] + seq[pos:]
                        if not ok(s2):
                            continue
                        t2 = rt(s2)
                        dv = rv(s2) - base_v
                        sc = dv / max(0.2, t2 - base_t)
                        if noise:
                            sc *= 1.0 + noise * (self.rng.random() - 0.5)
                        if sc > bscore:
                            best, bscore, bpos = i, sc, pos
                if best is None:
                    return seq
                seq.insert(bpos, best)
                left.discard(best)

        def two_opt(seq):
            improved = True
            bt = rt(seq)
            while improved:
                improved = False
                for i in range(len(seq) - 1):
                    for j in range(i + 1, len(seq)):
                        s2 = seq[:i] + seq[i:j + 1][::-1] + seq[j + 1:]
                        t2 = rt(s2)
                        if t2 < bt - 1e-6 and ok(s2):
                            seq, bt, improved = s2, t2, True
            return seq

        def fill(seq):
            # after 2-opt saved time, try to insert more
            left = [i for i in reachable if i not in seq]
            changed = True
            while changed:
                changed = False
                bv = rv(seq)
                best = None
                for i in left:
                    for pos in range(len(seq) + 1):
                        s2 = seq[:pos] + [i] + seq[pos:]
                        if ok(s2):
                            g = rv(s2) - bv
                            if best is None or g > best[0]:
                                best = (g, s2, i)
                if best and best[0] > 0:
                    seq = best[1]
                    left.remove(best[2])
                    changed = True
            return seq

        t0 = time.time()
        best = fill(two_opt(greedy()))
        best_v = rv(best)
        while time.time() - t0 < budget_s:
            s = fill(two_opt(greedy(noise=0.6)))
            v = rv(s)
            if v > best_v + 1e-6 or (abs(v - best_v) < 1e-6 and rt(s) < rt(best)):
                best, best_v = s, v
        if seed and self.route_commit:
            # C1: keep driving the current order (new bottles may be inserted)
            # unless the new order is clearly better
            idx = {}
            for i, nd in enumerate(nodes):
                if nd.kind == "bottle":
                    idx[id(nd.ref)] = i
            sseq = []
            for sn in seed:
                if sn.kind == "bottle" and id(sn.ref) in idx and idx[id(sn.ref)] not in sseq:
                    cand = sseq + [idx[id(sn.ref)]]
                    if ok(cand):
                        sseq = cand
            if sseq:
                sseq = fill(sseq)
                sv = rv(sseq)
                if best_v <= sv * (1.0 + self.route_commit) + 1e-6:
                    best, best_v = sseq, sv
                    self.last_commit = True
                else:
                    self.last_commit = False
        route = [nodes[i] for i in best]
        self.last_route = route
        self.last_route_time = rt(best)
        self.last_route_value = best_v
        return route

    def path_to(self, pose, node):
        return self.grid.path(pose[:2], (node.x, node.y))
