"""Command-line helpers that run without ROS.

  python3 -m c05_planner.cli check bottles_prior.json [--start left]
      -> validates the photo file and prints the planned order + expected points
  python3 -m c05_planner.cli sim [--start left] [--prior file] [--seed 3] [--svg out.svg]
"""
import argparse
import json
import random
import sys

from .field import Field
from .mission import Mission, load_prior_file
from .sim import Sim, practice_layout, perturb


def check_main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--start", default="left")
    a = ap.parse_args(argv)
    f = Field()
    bottles, problems = load_prior_file(a.file, f)
    print("problems:", problems or "none")
    if not bottles:
        print("-> robot would use Mode A (explore)")
        return 1
    counts = {}
    for c, *_ in bottles:
        counts[c] = counts.get(c, 0) + 1
    print("bottles:", len(bottles), counts)
    m = Mission(field=f, start=a.start, prior_file=a.file, mode="prior", log=print)
    m.prestart()
    for i, n in enumerate(m.route, 1):
        lab = n.ref.label if n.kind == "bottle" else "explore"
        print("%2d. %-7s %-6s (%.2f, %.2f)" % (i, lab, n.color or "", n.x, n.y))
    return 0


def svg(trace, lay, field, path):
    W, H, s = field.W, field.H, 200
    Y = lambda y: (H - y) * s
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d">' % (W * s, H * s),
           '<rect width="100%" height="100%" fill="#fff" stroke="#000"/>']
    for x1, y1, x2, y2 in field.segments.values():
        out.append('<line x1="%f" y1="%f" x2="%f" y2="%f" stroke="#000" stroke-width="4"/>' % (x1 * s, Y(y1), x2 * s, Y(y2)))
    cx, cy, r = field.circle
    out.append('<circle cx="%f" cy="%f" r="%f" fill="none" stroke="#000" stroke-width="4"/>' % (cx * s, Y(cy), r * s))
    col = {"blue": "#2563eb", "red": "#dc2626", "yellow": "#ca8a04", "green": "#16a34a"}
    for c, x, y, *_ in lay:
        out.append('<circle cx="%f" cy="%f" r="7" fill="%s"/>' % (x * s, Y(y), col[c]))
    pts = " ".join("%f,%f" % (t[1] * s, Y(t[2])) for t in trace)
    out.append('<polyline points="%s" fill="none" stroke="#f97316" stroke-width="2"/>' % pts)
    out.append("</svg>")
    open(path, "w").write("\n".join(out))


def sim_main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--start", default="left")
    ap.add_argument("--prior", default=None)
    ap.add_argument("--seed", type=int, default=0, help="0 = practice layout, >0 = 1/3 moved")
    ap.add_argument("--svg", default=None)
    a = ap.parse_args(argv)
    f = Field()
    lay = practice_layout()
    if a.seed:
        lay = perturb(lay, f, random.Random(a.seed))
    m = Mission(field=f, start=a.start, prior_file=a.prior,
                mode="prior" if a.prior else "explore", log=print)
    r = Sim(lay, field=f, seed=a.seed).run(m)
    print({k: v for k, v in r.items() if k != "trace"})
    if a.svg:
        svg(r["trace"], lay, f, a.svg)
    return 0


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    sys.exit(check_main(sys.argv[2:]) if cmd == "check" else sim_main(sys.argv[2:]))
