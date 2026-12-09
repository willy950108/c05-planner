"""Scoreboard + bottle tracker shared by Mode A (explore) and Mode B (prior file).

Bottle states:
  expected    - from the photo file or a soft prior, not confirmed by the camera yet
  upright     - seen standing by the camera
  hit_pending - robot drove through it, waiting for confirmation
  fallen      - scored (seen fallen, or not seen standing again after a hit)
  missing     - was expected but the camera looked at the spot and saw nothing
"""
import math
from .field import RULES

COLORS = ("blue", "red", "yellow", "green")


class Bottle:
    _next = 0

    def __init__(self, color, x, y, state, conf=1.0, source="camera", label=None):
        self.id = Bottle._next
        Bottle._next += 1
        self.color = color
        self.x, self.y = x, y
        self.state = state
        self.conf = conf          # probability that a bottle really stands there
        self.source = source      # camera | photo | prior
        self.label = label        # e.g. P07 from the photo
        self.seen = 0
        self.misses = 0           # times the spot was in view with no match
        self.attempts = 0
        self.hit_time = None
        self.last_seen = None

    def as_dict(self):
        return {"id": self.id, "label": self.label, "color": self.color,
                "x": round(self.x, 3), "y": round(self.y, 3), "state": self.state,
                "conf": round(self.conf, 2), "source": self.source,
                "seen": self.seen, "attempts": self.attempts}


class Scoreboard:
    ACTIVE = ("expected", "upright", "hit_pending")

    def __init__(self, rules=RULES, assoc_radius=0.20, merge_radius=0.10):
        self.rules = rules
        self.bottles = []
        self.assoc_radius = assoc_radius
        self.merge_radius = merge_radius
        self.events = []
        self.score_offset = 0      # points of earlier attempts (second chance restarts at 0)

    # ---------- setup ----------
    def add_prior(self, color, x, y, conf, source, label=None):
        b = Bottle(color, x, y, "expected", conf, source, label)
        self.bottles.append(b)
        return b

    # ---------- scoring ----------
    def value(self, color):
        return self.rules["values"][color]

    def fallen_count(self, color):
        return sum(1 for b in self.bottles if b.color == color and b.state == "fallen")

    def score(self):
        s = sum(self.value(b.color) for b in self.bottles if b.state == "fallen")
        if self.fallen_count("red") >= self.rules["counts"]["red"]:
            s += self.rules["red_bonus"]
        return s

    def reds_remaining(self):
        return self.rules["counts"]["red"] - self.fallen_count("red")

    def max_total(self):
        r = self.rules
        return sum(r["values"][c] * n for c, n in r["counts"].items()) + r["red_bonus"]

    def unseen_count(self):
        """Bottles the rules promise that we have not located yet."""
        n = 0
        for c, total in self.rules["counts"].items():
            known = sum(1 for b in self.bottles if b.color == c and b.state != "missing"
                        and b.source != "prior")
            n += max(0, total - known)
        return n

    def targets(self):
        return [b for b in self.bottles if b.state in ("expected", "upright")]

    def attempt_score(self):
        """Points of the current attempt (rules: the second attempt starts from 0)."""
        s = sum(self.value(b.color) for b in self.bottles
                if b.state == "fallen" and not getattr(b, "counted_before", False))
        reds = sum(1 for b in self.bottles if b.color == "red" and b.state == "fallen"
                   and not getattr(b, "counted_before", False))
        if reds >= self.rules["counts"]["red"]:
            s += self.rules["red_bonus"]
        return s

    def summary(self):
        by = {}
        for b in self.bottles:
            by[b.state] = by.get(b.state, 0) + 1
        return {"score": self.attempt_score(), "fallen_total": self.score(), "max": self.max_total(),
                "reds_remaining": self.reds_remaining(),
                "remaining_value": sum(self.value(b.color) * b.conf for b in self.targets()),
                "states": by, "unseen": self.unseen_count()}

    # ---------- camera updates ----------
    def update_detections(self, dets, now, visible_fn):
        """dets: list of dict(color in COLORS|'fallen', x, y, conf) in field frame.
        visible_fn(x, y) -> True if that ground point is inside the reliable view."""
        used = set()
        for d in dets:
            c = d["color"]
            best, bd = None, self.assoc_radius
            for b in self.bottles:
                if b.state in ("missing",):
                    continue
                if c != "fallen" and b.color != c:
                    continue
                if c == "fallen" and b.state == "fallen":
                    continue
                dd = math.hypot(b.x - d["x"], b.y - d["y"])
                if dd < bd and b.id not in used:
                    best, bd = b, dd
            if c == "fallen":
                if best is not None and best.state in ("hit_pending", "upright", "expected"):
                    self._set(best, "fallen", now, "seen fallen")
                    used.add(best.id)
                continue
            if best is None:
                nb = Bottle(c, d["x"], d["y"], "upright", 1.0, "camera")
                nb.seen, nb.last_seen = 1, now
                self.bottles.append(nb)
                used.add(nb.id)
                # a camera bottle replaces a soft prior of the same color nearby-ish
                self._absorb_prior(nb)
                continue
            used.add(best.id)
            a = 0.3 if best.seen > 2 else 0.6
            best.x += a * (d["x"] - best.x)
            best.y += a * (d["y"] - best.y)
            best.seen += 1
            best.misses = 0
            best.last_seen = now
            best.conf = 1.0
            if best.state == "expected":
                self._set(best, "upright", now, "confirmed")
            elif best.state == "hit_pending" and now - best.hit_time > 1.5:
                self._set(best, "upright", now, "still standing")
        # negative evidence: things we expected in view but did not see
        for b in self.bottles:
            if b.id in used or b.state not in ("expected", "upright", "hit_pending"):
                continue
            if visible_fn(b.x, b.y):
                b.misses += 1
                if b.state == "hit_pending" and b.misses >= 3:
                    self._set(b, "fallen", now, "gone after hit")
                elif b.state == "expected" and b.misses >= (6 if b.source == "photo" else 3):
                    self._set(b, "missing", now, "not at expected spot")
                elif b.state == "upright" and b.misses >= 8:
                    # probably knocked by something else or a false detection
                    self._set(b, "fallen" if b.seen >= 3 else "missing", now, "vanished")

    def _absorb_prior(self, nb):
        for b in self.bottles:
            if b.source == "prior" and b.state == "expected" and b.color == nb.color \
                    and math.hypot(b.x - nb.x, b.y - nb.y) < 0.45:
                b.state = "missing"
                return

    def mark_hit(self, b, now):
        b.attempts += 1
        b.hit_time = now
        b.misses = 0
        self._set(b, "hit_pending", now, "hit")

    def tick(self, now, timeout=4.0):
        """A hit we never got to look at again is counted as fallen."""
        for b in self.bottles:
            if b.state == "hit_pending" and now - b.hit_time > timeout:
                self._set(b, "fallen", now, "assumed after hit")

    def _set(self, b, state, now, why):
        if b.state != state:
            self.events.append((round(now, 2), b.id, b.color, b.state, state, why))
            b.state = state
