import json
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from c05_planner.field import Field  # noqa: E402
from c05_planner.grid import Grid  # noqa: E402
from c05_planner.mission import Mission, load_prior_file  # noqa: E402
from c05_planner.scoreboard import Scoreboard  # noqa: E402
from c05_planner.sim import Sim, practice_layout  # noqa: E402


def test_starts_legal_and_lines_illegal():
    f = Field()
    for s in f.starts.values():
        assert f.legal(s[0], s[1])
    assert not f.legal(0.30, 1.70)      # on S1
    assert not f.legal(1.80, 1.00)      # circle centre
    assert not f.legal(0.01, 1.00)      # border


def test_paths_never_cross_a_line():
    f = Field()
    g = Grid(f)
    pts = [(0.15, 1.75), (3.35, 0.15), (0.244, 0.227), (3.395, 1.772), (1.8, 1.84), (1.8, 0.16)]
    for a in pts:
        for b in pts:
            if a == b:
                continue
            p = g.path(a, b)
            assert p, (a, b)
            for u, v in zip(p, p[1:]):
                assert f.segment_legal(u, v, step=0.005) or not f.legal(*u), (a, b, u, v)


def test_prior_loader_formats_and_fallback():
    f = Field()
    d = tempfile.mkdtemp()
    good = os.path.join(d, "g.json")
    json.dump({"bottles": [{"id": "P%d" % i, "color": "藍", "x_cm": 50 + 10 * i, "y_cm": 100}
                           for i in range(6)]}, open(good, "w"))
    b, prob = load_prior_file(good, f)
    assert b and len(b) == 6 and abs(b[0][1] - 0.5) < 1e-9
    bad = os.path.join(d, "b.json")
    open(bad, "w").write("{not json")
    assert load_prior_file(bad, f)[0] is None
    assert load_prior_file(os.path.join(d, "missing.json"), f)[0] is None
    m = Mission(prior_file=bad, mode="auto", log=lambda s: None)
    assert m.prestart() == "A-explore"


def test_scoreboard_red_bonus_and_hits():
    sb = Scoreboard()
    reds = [sb.add_prior("red", 0.5 + 0.2 * i, 1.0, 1.0, "photo") for i in range(6)]
    for r in reds[:5]:
        r.state = "fallen"
    assert sb.score() == 10
    reds[5].state = "fallen"
    assert sb.score() == 15
    b = sb.add_prior("blue", 2.0, 0.5, 1.0, "photo")
    sb.mark_hit(b, 10.0)
    sb.tick(15.0)
    assert b.state == "fallen"


def test_zero_velocity_before_start():
    m = Mission(log=lambda s: None)
    m.prestart()
    assert m.step(0.0, m.start_pose, []) == (0.0, 0.0)


def test_sim_short_run_no_out():
    m = Mission(start="left", mode="explore", run_time=20.0, log=lambda s: None)
    r = Sim(practice_layout(), seed=2).run(m)
    assert r["out"] is None
    assert r["score"] > 0


def test_restart_keeps_map_and_skips_fallen():
    m = Mission(start="right", mode="explore", run_time=60.0, log=lambda s: None)
    m.prestart()
    m.run_start(0.0)
    b = m.sb.add_prior("blue", 1.0, 1.0, 1.0, "photo")
    b.state = "fallen"
    m.restart(20.0)              # default: the other start zone
    assert m.start_name == "left"
    assert b.state == "fallen" and getattr(b, "counted_before", False)
    assert abs(m.time_left(20.0) - 40.0) < 1e-6
    assert m.sb.attempt_score() == 0


def test_guard_mode_forward_only_no_ir_latch():
    f = Field(ir_safe=True)
    m = Mission(field=f, start="right", mode="explore", run_time=25.0, v_max=0.18,
                w_max=0.42, forward_only=True, cam_offset=0.027, log=lambda s: None)
    r = Sim(practice_layout(), field=f, seed=3).run(m)
    assert r["out"] is None, r["out"]


def test_team_field_json_converts():
    d = {"width": 3.6, "height": 2.0, "black_line_width": 0.02, "circle": [1.8, 1.0, 0.3],
         "walls": [[0.3, 1.5, 0.3, 2.0]], "gate_walls": [[0.5, 0, 0.5, 0.5]],
         "gates": [{"mouth": [0.27, 0.5], "heading_deg": -90, "bounds": [0, 0, 0.5, 0.5]}],
         "diamonds": [[1.8, 0.18], [1.8, 1.82]], "starts": {"right": [3.35, 0.16, 180]}}
    p = os.path.join(tempfile.mkdtemp(), "f.json")
    json.dump(d, open(p, "w"))
    f = Field.from_json(p)
    assert not f.legal(0.30, 1.70) and f.legal(1.0, 1.0)


def test_restart_ignored_before_first_start_and_no_reverse():
    m = Mission(start="right", mode="explore", forward_only=True, log=lambda s: None)
    m.prestart()
    assert m.restart(1.0) is False and m.state == "armed"
    m.run_start(0.0)
    pose = m.start_pose
    for k in range(200):              # static odometry: wheels in the air
        v, w = m.step(k * 0.05, pose, [])
        assert v >= 0.0


def test_watchdog_keeps_moving_when_planner_fails():
    """Planner throwing every tick from t=5 s: the watchdog must keep the robot
    moving (rules: 10 s still ends the run) without going out."""
    import random
    from c05_planner.sim import Sim, practice_layout, perturb
    from c05_planner.mission import Mission
    from c05_planner.field import Field
    f = Field()
    lay = perturb(practice_layout(), f, random.Random(2))
    m = Mission(field=f, start="left", mode="explore", log=lambda s: None,
                v_max=0.22, w_max=1.0, forward_only=True, cam_offset=0.027)
    core = m._step_core

    def broken(now, p, d):
        if now > 5:
            raise RuntimeError("planner bug")
        return core(now, p, d)
    m._step_core = broken
    m.run_time = 30
    r = Sim(lay, field=f, seed=2).run(m)
    assert r["out"] is None, r["out"]
    assert getattr(m, "wd_count", 0) >= 1


def test_photo_correction_v0312():
    """Photo-tool files are un-stretched, yellows snap to the diamonds and
    slightly-outside bottles are pulled in instead of dropped."""
    import json, os, tempfile
    from c05_planner.field import Field
    from c05_planner.mission import load_prior_file
    f = Field()
    bs = [{"id": "Q%d" % i, "color": "blue", "x_m": 0.5 + 0.4 * i, "y_m": 1.0} for i in range(5)]
    bs += [{"id": "Y1", "color": "yellow", "x_m": 1.81, "y_m": 1.97},
           {"id": "T1", "color": "blue", "x_m": 2.5, "y_m": 2.10},     # 10 cm above the top edge
           {"id": "F1", "color": "blue", "x_m": 2.5, "y_m": 2.60}]     # far out: dropped
    p = os.path.join(tempfile.mkdtemp(), "p.json")
    json.dump({"source": "photo", "bottles": bs}, open(p, "w"))
    b, prob = load_prior_file(p, f)
    d = {x[3]: x for x in b}
    assert d["Y1"][1:3] == (1.80, 1.82)
    assert "F1" not in d and d["T1"][2] <= f.H - 0.05
    assert abs(d["Q0"][1] - (0.065 + 0.957 * 0.5)) < 1e-9
    f.photo_corr = dict(f.photo_corr, on=False, clamp=0.0)
    b, prob = load_prior_file(p, f)
    assert {x[3] for x in b} == {"Q0", "Q1", "Q2", "Q3", "Q4", "Y1"}
