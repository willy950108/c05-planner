"""Several remembered practice layouts (patch on top of practice mode).

prior_file in practice mode:  "dayA.json;dayB.json,dayB2.json;dayC.json"
  ';' separates LAYOUTS, ',' separates photos of the SAME layout (averaged).

At bring-up every layout gets its own precomputed route. The robot starts
with a BLEND of all layouts (a bottle's confidence = how many layouts agree).
As soon as the camera has confirmed a few bottles (already while standing in
the start zone, before the start button), they are matched against each
layout. A clear match swaps the blend for that layout (and, if still in the
start zone, its precomputed route). No clear match: keep the blend; moved
bottles are dropped when their spot is seen empty and new ones are added,
like single-layout practice mode.
"""
import math


def cluster_layouts(layouts, r=0.15):
    """-> [(color, x, y, n_layouts)] merging same-colour bottles closer than r."""
    groups = []
    for k, lay in enumerate(layouts):
        for c, x, y, _lab in lay:
            best, bd = None, r
            for g in groups:
                if g[0] == c and k not in g[4]:
                    d = math.hypot(g[1] / g[3] - x, g[2] / g[3] - y)
                    if d < bd:
                        best, bd = g, d
            if best is None:
                groups.append([c, x, y, 1, {k}])
            else:
                best[1] += x; best[2] += y; best[3] += 1; best[4].add(k)
    return [(g[0], g[1] / g[3], g[2] / g[3], len(g[4])) for g in groups]


def match_scores(layouts, observed, r=0.15):
    """observed: [(color, x, y)] camera-confirmed bottles.
    -> list of fraction of observed bottles that each layout explains."""
    out = []
    for lay in layouts:
        used, hit = set(), 0
        for c, x, y in observed:
            best, bd = None, r
            for i, (lc, lx, ly, _l) in enumerate(lay):
                if lc == c and i not in used:
                    d = math.hypot(lx - x, ly - y)
                    if d < bd:
                        best, bd = i, d
            if best is not None:
                used.add(best)
                hit += 1
        out.append(hit / max(1, len(observed)))
    return out


class LayoutMemory:
    def __init__(self, mission, layouts, min_obs=4, match_frac=0.85, margin=0.25):
        self.m = mission
        self.layouts = layouts
        self.min_obs, self.match_frac, self.margin = min_obs, match_frac, margin
        self.routes = [None] * len(layouts)
        self.bottles = [None] * len(layouts)
        self.chosen = None          # index of the matched layout
        self.decided = False
        self.scores = None

    # ---------------------------------------------------------------- bring-up
    def install_blend(self):
        n = len(self.layouts)
        for c, x, y, k in cluster_layouts(self.layouts):
            conf = 0.3 + 0.6 * k / n
            self.m.sb.add_prior(c, x, y, conf, "practice", "blend %d/%d" % (k, n))

    def precompute(self, solve):
        """solve() -> route, called with the scoreboard holding one layout."""
        sb = self.m.sb
        keep = sb.bottles
        for k, lay in enumerate(self.layouts):
            sb.bottles = []
            for c, x, y, lab in lay:
                sb.add_prior(c, x, y, self.m.practice_match_conf, "practice", lab)
            self.bottles[k] = sb.bottles
            self.routes[k] = solve()
        sb.bottles = keep

    # ------------------------------------------------------------------ match
    def observed(self):
        return [(b.color, b.x, b.y) for b in self.m.sb.bottles
                if b.seen >= 2 and b.state in ("upright", "hit_pending", "fallen")]

    def update(self, armed):
        """Returns True when the active bottle set changed."""
        if self.decided:
            return False
        obs = self.observed()
        if len(obs) < self.min_obs:
            return False
        sc = match_scores(self.layouts, obs)
        self.scores = sc
        order = sorted(range(len(sc)), key=lambda i: -sc[i])
        best = order[0]
        second = sc[order[1]] if len(order) > 1 else 0.0
        if sc[best] >= self.match_frac and sc[best] - second >= self.margin * 0.5:
            self._switch(best, armed)
            return True
        if len(obs) >= 2 * self.min_obs:
            self.decided = True        # no layout fits: stay on the blend
            self.m.log("layout memory: no match (scores %s), keeping the blend"
                       % [round(s, 2) for s in sc])
        return False

    def _switch(self, k, armed):
        sb = self.m.sb
        self.chosen, self.decided = k, True
        # drop blend priors nobody has confirmed yet
        sb.bottles = [b for b in sb.bottles if not (b.source == "practice" and b.state == "expected")]
        live = [b for b in sb.bottles if b.state != "missing"]
        for b in self.bottles[k]:
            if any(o.color == b.color and math.hypot(o.x - b.x, o.y - b.y) < 0.15 for o in live):
                continue        # already known from the camera
            b.state, b.misses = "expected", 0
            sb.bottles.append(b)
        if armed and self.routes[k]:
            alive = set(id(b) for b in sb.bottles)
            self.m.route = [n for n in self.routes[k] if n.kind != "bottle" or id(n.ref) in alive]
        self.m.dirty = not armed
        self.m.log("layout memory: matched layout %d (scores %s)%s"
                   % (k + 1, [round(s, 2) for s in self.scores],
                      ", using its precomputed route" if armed else ""))
