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

    def __init__(self, rules=RULES, assoc_radius=0.20, merge_radius=0.10, practice_misses=3):
        self.practice_misses = practice_misses   # in-view misses before a practice-photo bottle is dropped
        # v0.3.2 (runs 13-20): stricter 'missing'
        self.strict_missing = True       # missing only after missing_time s continuously in view, unseen
        self.missing_time = 1.5
        self.missing_candidates = True   # a missing photo bottle stays a low-value target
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
        return [b for b in self.bottles if b.state in ("expected", "upright") or (
            self.missing_candidates and b.state == "missing" and b.source in ("photo", "practice"))]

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
        return {"live_tracks": self.live_count(), "score": self.attempt_score(), "fallen_total": self.score(), "max": self.max_total(),
                "reds_remaining": self.reds_remaining(),
                "remaining_value": sum(self.value(b.color) * b.conf for b in self.targets()),
                "states": by, "unseen": self.unseen_count()}

    # ---------- camera updates ----------
    def update_detections(self, dets, now, visible_fn, max_range=1.3):
        """dets: list of dict(color in COLORS|'fallen', x, y[, r]) in field frame,
        r = distance from the robot (m). visible_fn(x, y) -> True if that
        ground point is inside the reliable view.

        Robust against the real vision stream (first robot run 2026-12-09
        produced 100+ ghost tracks): far detections (> max_range) are ignored,
        the gate grows with range, a new bottle is only 'tentative' until it is
        seen twice, duplicates are merged, and no colour can exceed the count
        the rules allow."""
        used = set()
        for d in dets:
            c = d["color"]
            r = d.get("r", 0.6)
            if r > max_range:
                continue
            gate = 0.12 + 0.12 * r
            best, bd = None, gate
            for bt in self.bottles:
                if bt.id in used:
                    continue
                if bt.state == "missing" and bt.source not in ("photo", "practice"):
                    continue
                if c != "fallen" and bt.color != c:
                    continue
                if c == "fallen" and bt.state == "fallen":
                    continue
                dd = math.hypot(bt.x - d["x"], bt.y - d["y"])
                if dd < bd:
                    best, bd = bt, dd
            if c == "fallen":
                if best is not None and best.state in ("hit_pending", "upright", "expected"):
                    self._set(best, "fallen", now, "seen fallen")
                    used.add(best.id)
                continue
            if best is None:
                # photo mode: anything near a photo bottle IS that bottle (the
                # photo is the truth for positions; colour can be mis-read)
                ph = [bt for bt in self.bottles if bt.source == "photo" and bt.id not in used
                      and bt.state != "fallen"]
                if ph:
                    near = min(ph, key=lambda bt: math.hypot(bt.x - d["x"], bt.y - d["y"]))
                    dn = math.hypot(near.x - d["x"], near.y - d["y"])
                    if dn < 0.25 + 0.10 * r and (near.color == c or dn < 0.15):
                        best = near
                    elif dn < 0.35:
                        continue          # never spawn a new bottle right next to a photo bottle
            if best is None and self._color_full(c):
                # colour already at its rule count: this must be one we know
                cands = [bt for bt in self.bottles if bt.color == c and bt.state not in ("missing", "fallen")
                         and bt.id not in used]
                if cands:
                    best = min(cands, key=lambda bt: math.hypot(bt.x - d["x"], bt.y - d["y"]))
                    if math.hypot(best.x - d["x"], best.y - d["y"]) > 0.5:
                        continue
                else:
                    continue
            if best is None:
                nb = Bottle(c, d["x"], d["y"], "tentative", 0.5, "camera")
                nb.seen, nb.last_seen, nb.first_seen = 1, now, now
                self.bottles.append(nb)
                used.add(nb.id)
                continue
            used.add(best.id)
            a = (0.08 if best.source == "photo" else (0.3 if best.seen > 2 else 0.5))
            if best.source == "practice" and best.state == "expected":
                a = 0.6        # practice-day position is only a hint
            best.x += a * (d["x"] - best.x)
            best.y += a * (d["y"] - best.y)
            best.seen += 1
            best.misses = 0
            best.miss_t0 = None
            best.last_seen = now
            if best.state == "missing":
                best.conf = 1.0
                self._set(best, "upright", now, "seen again")
            elif best.state == "tentative" and best.seen >= (3 if self.has_photo() else 2):
                best.conf = 1.0
                self._set(best, "upright", now, "confirmed new")
                self._absorb_prior(best)
            elif best.state == "expected":
                best.conf = 1.0
                self._set(best, "upright", now, "confirmed")
            elif best.state == "hit_pending" and now - best.hit_time > 1.5:
                self._set(best, "upright", now, "still standing")
        # tentative tracks that were not confirmed quickly are dropped
        self.bottles = [bt for bt in self.bottles
                        if not (bt.state == "tentative" and now - bt.last_seen > 2.0)]
        # negative evidence: things we expected in view but did not see
        for bt in self.bottles:
            if bt.id in used or bt.state not in ("expected", "upright", "hit_pending"):
                continue
            if visible_fn(bt.x, bt.y):
                bt.misses += 1
                if self.strict_missing:
                    # v0.3.2: missing only after missing_time s of CONTINUOUS
                    # in-view misses (a 0.5 s gap restarts the clock)
                    t0, tl = getattr(bt, "miss_t0", None), getattr(bt, "miss_last", None)
                    if t0 is None or tl is None or now - tl > 0.5:
                        bt.miss_t0 = t0 = now
                    bt.miss_last = now
                    gone = now - t0 >= self.missing_time
                    if bt.state == "hit_pending" and bt.misses >= 3:
                        self._set(bt, "fallen", now, "gone after hit")
                    elif bt.state in ("expected", "upright") and gone:
                        self._set(bt, "missing", now, "not seen for %.1f s in view" % (now - t0))
                        if bt.source in ("photo", "practice"):
                            bt.conf = min(bt.conf, 0.3)     # stays a low-value candidate
                    continue
                if bt.state == "hit_pending" and bt.misses >= 3:
                    self._set(bt, "fallen", now, "gone after hit")
                elif bt.state == "expected" and bt.misses >= (15 if bt.source == "photo" else
                                                             self.practice_misses if bt.source == "practice" else 3):
                    self._set(bt, "missing", now, "not at expected spot")
                elif bt.state == "upright" and bt.misses >= (15 if bt.source == "photo" else 8):
                    # never hit by us: treat as a false/moved detection, no points
                    self._set(bt, "missing", now, "vanished")
        self._merge_duplicates(now)

    def has_photo(self):
        return any(bt.source == "photo" for bt in self.bottles)

    def live_count(self):
        return sum(1 for bt in self.bottles if bt.state in ("tentative", "upright", "expected", "hit_pending"))

    def _color_full(self, c):
        n = sum(1 for bt in self.bottles if bt.color == c and bt.state not in ("missing",)
                and bt.source != "prior" and not (bt.source == "practice" and bt.state == "expected"))
        return n >= self.rules["counts"].get(c, 99)

    def _merge_duplicates(self, now, radius=0.15):
        act = [bt for bt in self.bottles if bt.state in ("tentative", "upright", "expected")]
        drop = set()
        for i, p in enumerate(act):
            if p.id in drop:
                continue
            for q in act[i + 1:]:
                if q.id in drop or q.color != p.color:
                    continue
                if math.hypot(p.x - q.x, p.y - q.y) < radius:
                    # a photo bottle always wins over a camera-only track
                    if (p.source == "photo") != (q.source == "photo"):
                        keep, gone = (p, q) if p.source == "photo" else (q, p)
                    else:
                        keep, gone = (p, q) if p.seen >= q.seen else (q, p)
                    keep.seen += gone.seen
                    drop.add(gone.id)
        if drop:
            self.bottles = [bt for bt in self.bottles if bt.id not in drop]

    def _absorb_prior(self, nb):
        for b in self.bottles:
            if b.source in ("prior", "practice") and b.state == "expected" and b.color == nb.color \
                    and math.hypot(b.x - nb.x, b.y - nb.y) < (0.45 if b.source == "prior" else 0.25):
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
