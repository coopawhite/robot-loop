"""buildloop core (5 Dec): judge, memory, doctor, execute (the dry-run gate), the closed loop, the CLI, and the
small additions to realarm/brickplan.py.  Stand-in eyes and hands and the PRETEND controller only: nothing here
talks to a robot.

    cd /home/claude/kit && python3 -m pytest -q tests/test_buildloop_core.py
"""
from __future__ import annotations

import json
import math
import os
import sys
import tempfile

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from buildloop import doctor as D  # noqa: E402
from buildloop import evaluate as E  # noqa: E402
from buildloop import loop as L  # noqa: E402
from buildloop import memory as M  # noqa: E402
from buildloop.execute import KitHands  # noqa: E402
from buildloop.types import Blueprint, ExecResult, Goal, Placement, Scene, SeenBrick, StepResult  # noqa: E402
from realarm import brickplan as BP  # noqa: E402
from realarm import config as C  # noqa: E402

CFG = C.load()
TL = C.touch_limits(CFG)
KINDS = BP.load_kinds()
CX, CY = TL["pr21_xy"]


@pytest.fixture(autouse=True)
def tmp_runs(tmp_path, monkeypatch):
    """Every test writes its memory and session logs under a temporary folder, never runs/buildloop."""
    monkeypatch.setattr(M, "ROOT", str(tmp_path / "buildloop"))
    monkeypatch.setattr(M, "MEMORY_FILE", str(tmp_path / "buildloop" / "memory.json"))
    yield tmp_path


def sb(id, kind="D2", colour="yellow", x=CX, y=CY, yaw=0.0, base=0.0, **kw):
    return SeenBrick(id=id, kind=kind, colour=colour, x=x, y=y, yaw=yaw, top=base + KINDS["kinds"][kind]["H"], **kw)


def scene(*bricks, **health):
    return Scene(bricks=tuple(bricks), health=dict(health or {"markers": {"A": 24, "B": 24}}))


def bp_of(rows, origin=(CX, CY, 0.0), name="test"):
    return L._bp(name, Goal(shape="custom"), origin, rows)


# ------------------------------------------------------------------ stand-in cell: eyes + hands
class StandIn:
    """A tiny pretend cell.  Runs a brickplan plan: the picked brick follows the cup (grip kept), lands where
    the cup lets go plus a systematic robot error `err` (dx, dy mm), on whatever is under it (6.8 mm high, on
    its studs, if it lands more than `align` mm off the stud grid of a brick under it, else snapped onto it).
    look() reports every brick (noise-free)."""

    def __init__(self, bricks, err=(6.0, 0.0), align=4.75, lift=True, plan_ends_parked=False):
        self.b = {b.id: dict(kind=b.kind, colour=b.colour, x=b.x, y=b.y, yaw=b.yaw, base=b.top - KINDS["kinds"][b.kind]["H"])
                  for b in bricks}
        self.err, self.align, self.lift = err, align, lift
        self.plans, self.parks, self.looks = [], 0, 0
        self.plan_ends_parked = plan_ends_parked
        self.blind = 0

    def look(self, why=""):
        self.looks += 1
        if self.blind > 0:
            self.blind -= 1
            return Scene(bricks=(), health={"ok": False, "why": "blinded"})
        return Scene(bricks=tuple(SeenBrick(i, d["kind"], d["colour"], d["x"], d["y"], d["yaw"],
                                            d["base"] + KINDS["kinds"][d["kind"]]["H"]) for i, d in self.b.items()),
                     health={"markers": {"A": 24, "B": 24}})

    def park(self):
        self.parks += 1
        return ExecResult(True, 0, "parked")

    def execute(self, plan, label):
        self.plans.append(plan)
        for m in plan["bricks"].get("moves", []):
            d = self.b[m["brick"]]
            if not self.lift:
                continue
            pl = next(s for s in plan["steps"] if s["op"] == "place" and s.get("part") == m["brick"])
            g = m.get("grip") or [0.0, 0.0]
            yaw = m["to"][2] + (m.get("aim") or [0, 0, 0])[2]
            gx, gy = BP._rot(yaw, g)
            x, y = pl["xyz_mm"][0] - gx + self.err[0], pl["xyz_mm"][1] - gy + self.err[1]
            d.update(x=x, y=y, yaw=yaw, base=m["base"])
            for oid, o in self.b.items():            # on a brick: snap or sit on the studs
                if oid == m["brick"] or abs(o["base"] + KINDS["kinds"][o["kind"]]["H"] - m["base"]) > 1:
                    continue
                if math.hypot(o["x"] - x, o["y"] - y) < 40:
                    if math.hypot(o["x"] - x, o["y"] - y) <= self.align:
                        d.update(x=o["x"], y=o["y"])
                    else:
                        d["base"] = m["base"] + 6.8
        for s in plan["steps"]:                       # a re-seat push seats a brick on its studs
            if s["op"] == "place" and "re-seat" in s.get("note", ""):
                d = self.b[s["part"]]
                d["base"] = round(d["base"] - 6.8, 2) if d["base"] % 38.4 > 1 else d["base"]
        return ExecResult(True, 0, "stand-in ran it")


# ------------------------------------------------------------------ judge
def _tower2():
    return bp_of([{"kind": "D2", "colour": "yellow"},
                  {"kind": "D2", "colour": "yellow", "level": 1, "base": 38.4, "supports": (0,)}])


def test_judge_outcomes():
    bp = _tower2()
    p0, p1 = bp.placements
    before = scene(sb("a", x=CX - 150), sb("b", x=CX + 150))
    j = lambda after, pid="a", p=p0, **kw: E.judge(p, bp, before, after, None, pid, **kw).outcome
    assert j(scene(sb("a", x=CX + 2, y=CY - 2), sb("b", x=CX + 150))) == "placed"
    assert j(scene(sb("a", x=CX + 7), sb("b", x=CX + 150))) == "misplaced"
    assert j(scene(sb("a", x=CX, yaw=6), sb("b", x=CX + 150))) == "misplaced"
    assert j(scene(sb("a", x=CX - 150), sb("b", x=CX + 150))) == "not_lifted"
    assert j(scene(sb("b", x=CX + 150))) == "dropped"
    assert j(Scene(bricks=(), health={"ok": False})) == "not_seen"
    assert j(None) == "not_seen"
    # on its studs: 6.8 mm too high
    after = scene(sb("a", x=CX), sb("b", x=CX + 1, base=38.4 + 6.8))
    r = E.judge(p1, bp, scene(sb("a", x=CX), sb("b", x=CX + 150)), after, None, "b", built={0: "a"})
    assert r.outcome == "not_seated" and abs(r.err_top - 6.8) < 0.01, r
    # knocked: the built brick moved 8 mm while the second went on
    before2 = scene(sb("a", x=CX), sb("b", x=CX + 150))
    after2 = scene(sb("a", x=CX + 8), sb("b", x=CX + 8, base=38.4))
    r = E.judge(p1, bp, before2, after2, None, "b", built={0: "a"})
    assert r.outcome == "knocked" and "placement 0" in r.note, r
    # robot-loop's words for ours
    assert E.to_robot_loop(StepResult(0, "a", "misplaced", err_xy=7.0, err_top=0.0)) == "placed"   # 10 mm rule
    assert E.to_robot_loop(StepResult(0, "a", "misplaced", err_xy=12.0, err_top=0.0)) == "dropped"
    assert E.to_robot_loop(StepResult(0, "a", "not_seated", err_xy=1.0, err_top=6.8)) == "not_seated"
    assert E.to_robot_loop(StepResult(0, "a", "refused")) == "move_failed"


def test_judge_with_perception_match_and_reports():
    bp = _tower2()
    sc = scene(sb("a", x=CX + 1), sb("b", x=CX + 9, base=38.4))
    m = L._match(sc, bp, {0: "a", 1: "b"}, L.Ctx(None, None, session=M.Session(), memory=M.Memory(path=None)))
    r = E.judge(bp.placements[1], bp, scene(sb("a", x=CX), sb("b", x=CX + 150)), sc, m, "b", built={0: "a"})
    assert r.outcome == "misplaced" and abs(r.dx - 9.0) < 0.01
    rep = E.structure_report(bp, sc, {0: "a", 1: "b"})
    assert rep["placed"] == 1 and rep["total"] == 2 and not rep["complete"] and rep["max_err_mm"] == 9.0
    assert [p["status"] for p in rep["placements"]] == ["placed", "off"]
    met = E.session_metrics([StepResult(0, "a", "misplaced", err_xy=7), StepResult(0, "a", "placed", err_xy=2),
                             StepResult(1, "b", "placed", err_xy=1)])
    assert met["steps"] == 3 and met["first_try"] == 0.5 and met["placed"] == 2 and met["max_err_mm"] == 2


# ------------------------------------------------------------------ memory
def test_memory_damping_caps_and_policy_export(tmp_path):
    mem = M.Memory(path=str(tmp_path / "memory.json"))
    r = mem.learn_place("D2", 1, 4.0, 0.0, 1.0)
    assert r["after"]["dx"] == -2.0 and r["after"]["dyaw"] == -0.5          # half the error (damping 0.5)
    r = mem.learn_place("D2", 1, 20.0, 0.0)
    assert r["after"]["dx"] == -5.0                                            # step capped at 3 mm
    for _ in range(10):
        mem.learn_place("D2", 1, 20.0, 20.0, 20.0)
    c = mem.place("D2", 1)
    assert math.hypot(c.dx, c.dy) <= 10.0 + 1e-9 and abs(c.dyaw) <= 3.0       # total caps
    before = mem.place("D2", 1)
    mem.learn_place("D2", 1, 0.3, -0.2)                                        # camera noise: not learnt
    assert mem.place("D2", 1).dx == before.dx
    for _ in range(10):
        mem.raise_press("D2", 1)
    assert mem.place("D2", 1).press == 6.0                                     # press cap
    assert mem.place("D2", 2).dx == c.dx and mem.place("D2", 2).press == 0.0  # borrows the nearest level, not press
    mem.learn_pick("D7", 2.0, 0.0)
    assert mem.pick("D7").dx == -1.0
    p = mem.save("s1")
    assert os.path.isfile(p) and mem.version == 1
    mem.save("s2")
    assert os.path.isfile(p + ".bak")                                          # backup before each write
    again = M.Memory(path=p)
    assert again.version == 2 and again.place("D2", 1).press == 6.0
    pol = mem.to_policy()
    assert set(pol) == {"version", "trained_on", "hover_mm", "seat_mm", "default", "corrections", "slopes"}
    assert "yellow_2x4@1" in pol["corrections"] and "khaki_tall_2x4" in pol["corrections"]
    assert set(pol["corrections"]["yellow_2x4@1"]) == {"dx", "dy", "angle", "press"}
    out = mem.export_policy(str(tmp_path / "v2.json"))
    assert json.load(open(out))["version"] == 2
    frozen = M.Memory(path=p, frozen=True)
    assert frozen.learn_place("D2", 1, 5, 5) is None and frozen.save() is None


# ------------------------------------------------------------------ doctor
def R(i, outcome, **kw):
    return StepResult(i, "x", outcome, **kw)


def test_doctor_rules():
    a = D.after_step(R(0, "placed", err_xy=2.0, dx=2.0, dy=0.0), [], where=(CX, CY))
    assert a.kind == "next"
    a = D.after_step(R(0, "not_seated", err_top=6.8), [])
    assert a.kind == "reseat" and a.fix["press_place"] == 1.0
    a = D.after_step(R(0, "not_seated", err_top=6.8), [R(0, "not_seated")], reseats=1)
    assert a.kind == "retry"
    a = D.after_step(R(2, "misplaced", err_xy=7.0, dx=-7.0, dy=0.0), [R(2, "misplaced", err_xy=7, dx=-6.5, dy=0)],
                     where=(CX, CY))
    assert a.kind == "retry" and a.fix["learn"] and "2 times" in a.diagnosis
    a = D.after_step(R(1, "not_lifted"), [])
    assert a.kind == "retry" and not a.fix
    a = D.after_step(R(1, "not_lifted"), [R(1, "not_lifted")])
    assert a.fix["press_pick"] == 1.0 and a.fix["alt_grip"] and "seal" in a.why
    a = D.after_step(R(1, "dropped"), [])
    assert a.kind == "retry" and a.fix["slow"]
    a = D.after_step(R(1, "knocked", note="placement 0 (8 mm)"), [])
    assert a.kind == "repair"
    assert D.after_step(R(1, "not_seen"), [], relooks=0).kind == "relook"
    assert D.after_step(R(1, "not_seen"), [], relooks=2).kind == "stop"
    assert D.after_step(R(1, "refused", note="x"), []).kind == "relook"
    assert D.after_step(R(1, "refused", note="x"), [], relooks=1).kind == "stop"
    assert D.after_step(R(1, "move_failed"), []).kind == "stop"
    # stop rules: the same placement 3 times; 3 failures in a row
    a = D.after_step(R(3, "misplaced", err_xy=6, dx=6, dy=0), [R(3, "misplaced"), R(3, "not_lifted")])
    assert a.kind == "stop" and "Placement 3 failed 3 times" in a.why
    a = D.after_step(R(5, "dropped"), [R(3, "misplaced"), R(4, "not_lifted")])
    assert a.kind == "stop" and "in a row" in a.why
    # words
    assert D.direction(0, -5, 0, 400) == "towards the robot" and D.direction(0, 5, 0, 400) == "away from the robot"
    assert D.direction(5, 0, 0, 400) == "to the left (facing the robot)"      # left = robot +X (goal.py)
    assert D.direction(-5, 0, 0, 400) == "to the right (facing the robot)"


def test_doctor_before_session_refusals():
    ok = D.before_session(scene=scene(sb("a"), sb("b", kind="D7", colour="khaki")), limits=TL,
                          need={"yellow D2": 1, "khaki D7": 1})
    assert ok["ok"], ok["problems"]
    r = D.before_session(scene=scene(sb("a"), markers={"A": 2, "B": 24}), limits=TL)
    assert not r["ok"] and "camera A sees only 2" in r["problems"][0]
    r = D.before_session(scene=Scene(bricks=(), health={"markers": {"A": 24, "B": 24}}), limits=TL)
    assert not r["ok"] and "no bricks" in r["problems"][0]
    r = D.before_session(scene=scene(sb("a"), markers={"A": 24, "B": 24}, moved_deg={"B": 6.0}), limits=TL)
    assert not r["ok"] and "camera B has turned" in r["problems"][0]
    r = D.before_session(scene=scene(sb("a", colour="tan", kind="D7")), limits=TL, need={"khaki D7": 2})
    assert not r["ok"] and "needs 2 khaki D7 but the cameras see 1" in r["problems"][0]   # tan = khaki
    r = D.before_session(scene=scene(sb("a", x=1000.0)), limits=TL)
    assert not r["ok"] and "outside" in r["problems"][0]

    class Broken:
        def look(self, why=""):
            raise RuntimeError("USB unplugged")
    r = D.before_session(Broken())
    assert not r["ok"] and "USB unplugged" in r["problems"][0]


# ------------------------------------------------------------------ execute: the dry run gates the real run
def _runner(codes):
    calls = []

    def run(cmd, cwd, env, log_path, inherit):
        calls.append((list(cmd), inherit))
        if log_path:
            with open(log_path, "a") as f:
                f.write("dry run FAILED: simulator: 1 collision(s)\n" if codes[len(calls) - 1] else "dry run PASSED\n")
        return codes[len(calls) - 1]
    return run, calls


@pytest.fixture
def fake_guard(tmp_path, monkeypatch):
    """A stand-in `collide` package (the real collision guard is built elsewhere): importable, with a CLI."""
    import importlib
    d = tmp_path / "guardpkg" / "collide"
    d.mkdir(parents=True)
    (d / "__init__.py").write_text("")
    (d / "__main__.py").write_text("raise SystemExit(0)\n")
    monkeypatch.syspath_prepend(str(tmp_path / "guardpkg"))
    importlib.invalidate_caches()
    yield
    sys.modules.pop("collide", None)


def _plan():
    w = BP.World.from_bricks([{"id": "a", "kind": "D2", "colour": "yellow", "x": CX - 120, "y": CY - 80, "yaw": 0}], CFG)
    return BP.plan_move(w, "a", CX, CY, 0)


def test_dry_run_failure_never_builds_the_real_command(tmp_path, fake_guard):
    sess = M.Session(root=str(tmp_path))
    run, calls = _runner([0, 1])                                   # the guard passes, the dry run fails
    h = KitHands("real", session=sess, runner=run)
    r = h.execute(_plan(), "step 1")
    assert not r.ok and "Nothing was sent to the robot" in r.reason and "collision" in r.reason
    assert len(calls) == 2 and calls[0][0][2:4] == ["collide", "check"] and calls[1][0][2:4] == ["realarm", "dryrun"]
    assert not any("--real" in c for c in h.commands), h.commands          # the real command was never built
    assert os.path.isfile(r.plan_path) and r.plan_path.startswith(sess.plans)


def test_real_mode_runs_exactly_the_kit_command_after_a_pass(tmp_path, fake_guard):
    sess = M.Session(root=str(tmp_path))
    run, calls = _runner([0, 0, 0])
    h = KitHands("real", session=sess, runner=run, servo=True, say=lambda *a: None)
    r = h.execute(_plan(), "step 1")
    assert r.ok and len(calls) == 3
    (guard, _), (dry, inh0), (real, inh1) = calls
    assert guard[1:] == ["-m", "collide", "check", r.plan_path]
    assert dry[1:] == ["-m", "realarm", "dryrun", r.plan_path] and not inh0
    assert real[1:] == ["-m", "realarm", "run", r.plan_path, "--real", "--deadman-start", "--vacuum", "none",
                        "--servo"] and inh1                               # on the console itself
    assert "--mode" not in real and "auto" not in real                    # never AUTO


def test_dry_and_sim_modes_never_run_for_real(tmp_path):
    sess = M.Session(root=str(tmp_path))
    run, calls = _runner([0, 0, 0])
    h = KitHands("dry", session=sess, runner=run)
    assert h.execute(_plan(), "a").ok and h.park().ok
    assert all(c[0][3] == "dryrun" for c in calls) and len(calls) == 2
    cell = StandIn([sb("a", x=CX - 120)])
    cell.run_plan = cell.execute
    hs = KitHands("sim", session=sess, sim=cell, runner=lambda *a: pytest.fail("sim mode ran a subprocess"))
    assert hs.execute(_plan(), "a").ok and hs.commands == []
    with pytest.raises(ValueError):
        KitHands("auto")


def test_park_and_seat_plans_pass_the_real_dry_run(tmp_path):
    """The real dry run (validation, lab simulator, pretend controller) passes a step plan with a learnt aim, a
    grip offset, a per-brick press, the park move at the end, and a re-seat push."""
    from realarm.core import dryrun
    rows = [{"id": "y1", "kind": "D2", "colour": "yellow", "x": CX - 100, "y": CY - 80, "yaw": 0},
            {"id": "k1", "kind": "D7", "colour": "khaki", "x": CX, "y": CY, "yaw": 0, "fixed": True}]
    w = BP.World.from_bricks(rows, CFG)
    spec = {"origin": {"x": CX, "y": CY, "yaw": 0}, "placements": [
        {"kind": "D2", "at": [0, 0], "yaw": 0, "aim": [-4, 3, 1], "press": 17, "grip": [8, 0]}]}
    plan = BP.plan_build(w, spec, park=True)
    pl = [s for s in plan["steps"] if s["op"] == "place"][0]
    assert abs(pl["xyz_mm"][0] - round(CX + 8 * math.cos(math.radians(1)) - 4, 1)) < 0.2
    assert plan["bricks"]["moves"][0]["on"] == ["k1"]                      # the fixed brick is built on, not picked
    assert plan["steps"][-1]["xyz_mm"][:2] == list(BP.PARK_XY) and plan["steps"][-2]["op"] == "move"
    assert any(p["name"] == "k1" for p in plan["scene"]["parts"])            # fixed bricks are still obstacles
    for name, pl_ in (("step", plan), ("seat", BP.plan_seat(BP.World.from_bricks(rows, CFG), "k1", 3.0)),
                      ("park", BP.plan_park(CFG))):
        f = tmp_path / f"{name}.json"
        f.write_text(json.dumps(pl_))
        r = dryrun(str(f), CFG, out=lambda *a: None, folder=str(tmp_path / name))
        assert r["ok"], (name, r["reason"], r["problems"][:3])


def test_brickplan_defaults_unchanged_and_fixed_never_picked():
    rows = [{"id": "a", "kind": "D2", "colour": "yellow", "x": CX - 120, "y": CY - 80, "yaw": 0},
            {"id": "b", "kind": "D2", "colour": "yellow", "x": CX + 150, "y": CY, "yaw": 0, "fixed": True}]
    w = BP.World.from_bricks(rows, CFG)
    plan = BP.plan_move(w, "a", CX, CY, 0)
    pk, pl = [s for s in plan["steps"] if s["op"] in ("pick", "place")]
    assert pk["xyz_mm"][:2] == [round(CX - 120, 1), round(CY - 80, 1)] and pl["xyz_mm"][:2] == [round(CX, 1), round(CY, 1)]
    assert plan["steps"][-1]["op"] == "place" and "aim" not in plan["bricks"]["moves"][0]
    with pytest.raises(BP.BrickPlanError):
        BP.plan_move(BP.World.from_bricks(rows, CFG), "b", CX, CY, 0)        # fixed: never picked
    spec = {"origin": {"x": CX + 150, "y": CY, "yaw": 0}, "placements": [{"kind": "D2", "at": [0, 0], "yaw": 0}]}
    plan = BP.plan_build(BP.World.from_bricks(rows, CFG), spec)            # builds ON the fixed one
    assert plan["bricks"]["moves"][0]["brick"] == "a" and plan["bricks"]["moves"][0]["on"] == ["b"]
    with pytest.raises(BP.BrickPlanError):
        BP.plan_seat(BP.World.from_bricks(rows, CFG), "b", 9.0)              # push capped at 6 mm


# ------------------------------------------------------------------ the loop
def _ctx_kw(tmp_path):
    return dict(memory=M.Memory(path=str(tmp_path / "mem.json")), session=M.Session(root=str(tmp_path)),
                say=lambda *a: None)


def test_loop_converges_on_a_systematic_6mm_place_error(tmp_path):
    """A row of 4 with the arm landing every brick 6 mm off in +X: the first brick misses, the memory learns,
    and the later bricks land within 5 mm first time."""
    bricks = [sb(f"y{i}", x=CX - 160 + 100 * i, y=CY - 150) for i in range(4)]
    cell = StandIn(bricks, err=(6.0, 0.0))
    bp = bp_of([{"kind": "D2", "colour": "yellow", "u": u} for u in (-210.0, -70.0, 70.0, 210.0)],
               origin=(CX, CY + 40, 0.0), name="row of 4")
    kw = _ctx_kw(tmp_path)
    out = L.run_build(bp, cell, cell, mode="sim", **kw)
    assert out["ok"], (out["why"], [(r.placement, r.outcome, r.err_xy) for r in out["results"]])
    res = out["results"]
    assert res[0].outcome == "misplaced" and abs(res[0].dx - 6.0) < 0.01
    firsts = {}
    for r in res:
        firsts.setdefault(r.placement, r)
    assert all(firsts[i].outcome == "placed" for i in (2, 3)), [(r.placement, r.outcome, r.dx) for r in res]
    c = kw["memory"].place("D2", 0)
    assert -6.5 < c.dx < -3.0 and abs(c.dy) < 0.5, c
    assert out["report"]["complete"] and out["report"]["max_err_mm"] < 5.0
    assert os.path.isfile(kw["memory"].path)
    sess = kw["session"]
    ev = sess.read_events()
    assert {"look", "plan", "result", "blueprint", "structure"} <= {e["kind"] for e in ev}
    assert "DIAGNOSIS: Placement 0 landed 6 mm" in open(sess.log_path).read()
    assert open(sess.csv).read().count("\n") == len(res) + 1
    assert cell.parks >= len(res)                                          # parked before every look


def test_loop_reseats_a_brick_left_on_its_studs(tmp_path):
    bricks = [sb("a", x=CX - 150, y=CY - 150), sb("b", x=CX + 150, y=CY - 150)]
    cell = StandIn(bricks, err=(0.0, 0.0), align=-1.0)       # a brick put on another sits on its studs
    out = L.run_build(_tower2(), cell, cell, mode="sim", **_ctx_kw(tmp_path))
    outs = [r.outcome for r in out["results"]]
    assert outs == ["placed", "not_seated", "placed"], outs
    assert any("re-seat" in s.get("note", "") for p in cell.plans for s in p["steps"])
    assert out["ok"] and out["report"]["complete"]


def test_loop_stops_and_explains(tmp_path):
    cell = StandIn([sb("a", x=CX - 150, y=CY - 150)], lift=False)    # the cup never lifts anything
    out = L.run_build(bp_of([{"kind": "D2", "colour": "yellow"}]), cell, cell, mode="sim", **_ctx_kw(tmp_path))
    assert not out["ok"] and out["status"] == "stopped"
    assert [r.outcome for r in out["results"]] == ["not_lifted"] * 3 and "failed 3 times" in out["why"]


def test_loop_refusals(tmp_path):
    cell = StandIn([sb("a", x=CX - 150, y=CY - 150)])
    kw = _ctx_kw(tmp_path)
    out = L.run_build(bp_of([{"kind": "D7", "colour": "khaki"}]), cell, cell, mode="sim", **kw)
    assert out["status"] == "refused" and "khaki D7" in out["why"] and not cell.plans   # bricks it doesn't have
    bad = Blueprint("too tall", Goal(shape="tower"), (CX, CY, 0.0), (), problems=("too tall: 600 mm",))
    out = L.run_build(bad, cell, cell, mode="sim", **kw)
    assert out["status"] == "refused" and "too tall" in out["why"]
    out = L.run_build(bp_of([{"kind": "D2"}]), cell, cell, mode="sim", confirm=lambda w: False, **kw)
    assert out["status"] == "cancelled" and not cell.plans
    cell.blind = 99
    out = L.run_build(bp_of([{"kind": "D2"}]), cell, cell, mode="sim", **kw)
    assert out["status"] == "refused" and "cameras" in out["why"]
    cell.blind = 0
    empty = StandIn([])
    out = L.run_build(bp_of([{"kind": "D2"}]), empty, empty, mode="sim", **kw)
    assert out["status"] == "refused" and "no bricks" in out["why"]
    try:
        import buildloop.goal  # noqa: F401
    except ImportError:
        return
    out = L.run_build("make me a sandwich", cell, cell, mode="sim", **kw)
    assert out["status"] == "refused" and out["why"] and not cell.plans


def test_loop_dry_mode_failed_dry_run_is_refused_and_nothing_real(tmp_path):
    run, calls = _runner([0] + [1] * 20)                     # the park passes, every step's dry run fails
    sess = M.Session(root=str(tmp_path))
    hands = KitHands("dry", session=sess, runner=run)
    cell = StandIn([sb("a", x=CX - 150, y=CY - 150)])
    out = L.run_build(bp_of([{"kind": "D2", "colour": "yellow"}]), cell, hands, mode="dry",
                      memory=M.Memory(path=None), session=sess, say=lambda *a: None)
    assert out["status"] == "stopped" and all(r.outcome == "refused" for r in out["results"])
    assert all(c[0][3] == "dryrun" for c in calls) and not any("--real" in c for c in hands.commands)
    plan = json.load(open(out["results"][0].plan_path))
    assert plan["steps"][-1]["note"].startswith("park")                  # the park is in the step plan


def test_practice_and_evaluate_on_the_stand_in(tmp_path):
    bricks = [sb("y1", x=CX - 140, y=CY - 100), sb("y2", x=CX + 140, y=CY - 100),
              sb("k1", kind="D7", colour="khaki", x=CX - 140, y=CY + 90)]
    cell = StandIn(bricks, err=(4.0, -3.0))
    cell.free_area = lambda: (CX - 230, CX + 230, CY - 160, CY + 160)
    kw = _ctx_kw(tmp_path)
    pr = L.run_practice(cell, cell, 5, mode="sim", **kw)
    assert pr["ok"] and len(pr["tasks"]) == 5, pr["tasks"]
    assert [t["task"] for t in pr["tasks"]][:3] == ["rotate", "move", "stack2"]
    assert pr["memory_version"] >= 1
    learnt = M.Memory(path=kw["memory"].path)
    ev = L.evaluate_session(cell, cell, 2, mode="sim", memory=learnt, session=M.Session(root=str(tmp_path)),
                            say=lambda *a: None)
    assert ev["ok"] and len(ev["runs"]) == 2 and ev["stack_rate"] is not None
    assert learnt.version == pr["memory_version"]                       # frozen: the test learns nothing
    assert os.path.isfile(os.path.join(str(tmp_path), "evaluations.jsonl"))


def test_simworld_end_to_end_if_present(tmp_path):
    try:
        from buildloop.simworld import SimCell
    except ImportError:
        pytest.skip("buildloop.simworld not there yet")
    cell = SimCell(seed=1)
    cell.scatter([("D7", "khaki"), ("D7", "khaki"), ("D2", "yellow"), ("D2", "yellow")], seed=1)
    kw = _ctx_kw(tmp_path)
    hands = KitHands("sim", session=kw["session"], sim=cell)
    out = L.run_build(bp_of([{"kind": "D7", "colour": "khaki"},
                             {"kind": "D7", "colour": "khaki", "level": 1, "base": 76.8, "supports": (0,)}]),
                      cell, hands, mode="sim", **kw)
    assert out["ok"], (out["why"], [(r.outcome, r.err_xy) for r in out["results"]])


# ------------------------------------------------------------------ command line
def test_cli_look_and_repl(tmp_path, monkeypatch, capsys):
    import buildloop.__main__ as CLI
    cell = StandIn([sb("a", x=CX - 150, y=CY - 150), sb("b", x=CX + 150, y=CY - 150)], err=(0, 0))
    monkeypatch.setenv("BUILDLOOP_NO_CAMERAS", "1")
    monkeypatch.setattr(CLI, "make_eyes_hands", lambda *a, **k: (cell, cell))
    assert CLI.main(["look", "--session", "t1"]) == 0
    assert "2 brick(s)" in capsys.readouterr().out
    assert os.path.isfile(os.path.join(M.ROOT, "t1", "log.txt"))
    lines = iter(["what do you see", "undo last", "build a tower 2 bricks high", "undo last", "stop"])
    monkeypatch.setattr(L, "design", lambda goal, scene, ctx, origin=None: _tower2())

    class A:
        attempts, servo, yes = 3, False, True
    sess = M.Session(root=str(tmp_path))
    rc = CLI.repl(L, cell, cell, "sim", A(), M.Memory(path=None), sess, read=lambda p: next(lines))
    out = capsys.readouterr().out
    assert rc == 0 and "Nothing built yet" in out and "Done: 2/2" in out
    assert len(cell.plans) == 3                                           # 2 bricks built, 1 taken off again
    assert CLI._confirm("real", True, "plan", ask=lambda p: "y") is False   # real: --yes is not enough
    assert CLI._confirm("real", False, "plan", ask=lambda p: "yes") is True
    assert "HOLD THE DEADMAN" in capsys.readouterr().out


# ------------------------------------------------------------------ fixes from the e2e tests (5 Dec)
def test_knock_check_ignores_a_new_brick_on_its_studs_and_the_picked_brick():
    """A new brick left on its studs over the built one must not be taken for the built one (false knock)."""
    bp = _tower2()
    before = scene(sb("a", x=CX), sb("b", x=CX + 150))
    # hidden-camera view: only the new brick, 6.8 mm high on its studs and 4 mm along, is seen over the built one
    after = scene(sb("b", x=CX + 4, base=38.4 + 6.8))
    r = E.judge(bp.placements[1], bp, before, after, None, "b", built={0: "a"})
    assert r.outcome == "not_seated", r
    # the picked brick is never the built one, even when it starts where the built one should be
    before = scene(sb("b", x=CX + 2, y=CY), sb("a", x=CX, y=CY - 150))
    after = scene(sb("b", x=CX + 1, y=CY, base=38.4), sb("a", x=CX, y=CY - 150))
    r = E.judge(bp.placements[1], bp, before, after, None, "b", built={0: "a"})
    assert r.outcome != "knocked", r


def test_not_lifted_only_for_a_brick_meant_to_move():
    bp = bp_of([{"kind": "D2", "colour": "yellow", "yaw": 90.0}], origin=(CX, CY, 0.0))   # turn in place
    before = scene(sb("a", x=CX, y=CY, yaw=0.0))
    r = E.judge(bp.placements[0], bp, before, scene(sb("a", x=CX, y=CY, yaw=0.0)), None, "a")
    assert r.outcome == "misplaced" and abs(abs(r.err_yaw) - 90) < 0.01, r          # not "not_lifted"
    back = bp_of([{"kind": "D2", "colour": "yellow"}], origin=(CX + 10, CY, 0.0))     # a put-back 10 mm away
    r = E.judge(back.placements[0], back, before, scene(sb("a", x=CX, y=CY)), None, "a")
    assert r.outcome == "misplaced", r
    far = bp_of([{"kind": "D2", "colour": "yellow"}], origin=(CX + 100, CY, 0.0))
    r = E.judge(far.placements[0], far, before, scene(sb("a", x=CX, y=CY)), None, "a")
    assert r.outcome == "not_lifted", r


def test_memory_falls_back_to_the_mean_then_the_pick(tmp_path):
    mem = M.Memory(path=None)
    assert mem.place("D2", 2).dx == 0.0
    mem.learn_pick("D2", 4.0, 0.0)
    assert mem.place("D2", 2).dx == -2.0                       # the kind's pick correction
    for _ in range(6):
        mem.learn_place("D7", 0, 6.0, -4.0)
        mem.learn_place("D7", 1, 6.0, -4.0)
    c7 = mem.place("D7", 0)
    c = mem.place("D2", 2)                                     # no D2 data: the mean of all learnt places
    assert abs(c.dx - c7.dx) < 0.5 and abs(c.dy - c7.dy) < 0.5 and c.press == 0.0 and c.dx < -3
    mem.places["D7@0"].dx = 40.0                               # a mean beyond the caps is capped
    assert math.hypot(mem.place("D4", 0).dx, mem.place("D4", 0).dy) <= mem.total_cap + 1e-9


def test_run_build_is_not_ok_when_the_structure_is_incomplete(tmp_path, monkeypatch):
    bricks = [sb("a", x=CX - 150, y=CY - 150), sb("b", x=CX + 150, y=CY - 150)]
    cell = StandIn(bricks, err=(0.0, 0.0))
    real = E.structure_report

    def half(*a, **k):                                         # the last look sees only one brick in place
        r = real(*a, **k)
        return dict(r, complete=False, placed=1)
    monkeypatch.setattr(E, "structure_report", half)
    out = L.run_build(_tower2(), cell, cell, mode="sim", **_ctx_kw(tmp_path))
    assert out["ok"] is False and out["status"] == "stopped" and "1 of 2" in out["why"], out["why"]


# ------------------------------------------------------------------ fixes from the ops review (5 Dec)
class Recorder(StandIn):
    """Stand-in that records the order of hands calls and confirmations."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.calls = []

    def park(self):
        self.calls.append("park")
        return super().park()

    def execute(self, plan, label):
        self.calls.append("execute")
        return super().execute(plan, label)


def test_real_mode_asks_before_any_hands_call(tmp_path):
    cell = Recorder([sb("a", x=CX - 150, y=CY - 150), sb("b", x=CX + 150, y=CY - 150)], err=(0, 0))
    asked = []

    def confirm(words):
        asked.append(list(cell.calls))
        return False
    out = L.run_build(_tower2(), cell, cell, mode="real", confirm=confirm, **_ctx_kw(tmp_path))
    assert out["status"] == "cancelled" and asked == [[]] and cell.calls == []      # asked first, nothing moved
    out = L.run_build(_tower2(), cell, cell, mode="real", **_ctx_kw(tmp_path))      # no way to say yes: no move
    assert out["status"] == "cancelled" and cell.calls == []
    # the arm blocks the view: ask to park first; no -> nothing moves, yes -> park, then the plan's own yes
    cell.blind = 3
    out = L.run_build(_tower2(), cell, cell, mode="real", confirm=lambda w: False, **_ctx_kw(tmp_path))
    assert out["status"] == "cancelled" and cell.calls == []
    cell.blind = 3
    qs = []

    def yes(words):
        qs.append((words, list(cell.calls)))
        return True
    out = L.run_build(_tower2(), cell, cell, mode="real", confirm=yes, **_ctx_kw(tmp_path))
    assert "Park the arm clear" in qs[0][0] and qs[0][1] == [] and qs[1][1] == ["park"], qs
    assert out["ok"] and cell.calls[:2] == ["park", "park"]


def test_real_mode_practice_evaluate_and_undo_need_a_yes(tmp_path, capsys):
    import buildloop.__main__ as CLI
    cell = Recorder([sb("a", x=CX - 150, y=CY - 150), sb("b", x=CX + 150, y=CY - 150)], err=(0, 0))
    kw = _ctx_kw(tmp_path)
    assert not L.run_practice(cell, cell, 2, mode="real", **kw)["ok"] and cell.calls == []
    assert not L.run_practice(cell, cell, 2, mode="real", confirm=lambda w: False, **kw)["ok"] and cell.calls == []
    assert not L.evaluate_session(cell, cell, 1, mode="real", memory=M.Memory(path=None),
                                  session=kw["session"], say=lambda *a: None)["ok"] and cell.calls == []
    r = L.unbuild(cell, cell, _tower2(), {0: "a"}, 1, mode="real", session=kw["session"], say=lambda *a: None)
    assert not r["ok"] and cell.calls == []
    assert CLI.real_yes("real", "Practice: ...", ask=lambda p: "y") is False
    assert CLI.real_yes("real", "Practice: ...", ask=lambda p: "yes") is True
    assert CLI.real_yes("sim", "x", ask=lambda p: pytest.fail("sim must not ask")) is True

    class A:
        attempts, servo, yes = 3, False, True
    lines = iter(["practice 2", "no", "evaluate", "no", "stop"])
    rc = CLI.repl(L, cell, cell, "real", A(), M.Memory(path=None), kw["session"], read=lambda p: next(lines))
    assert rc == 0 and cell.calls == []                                   # each moving command asked; both said no


def test_session_names_are_unique():
    names = {M.Session().name for _ in range(5)}
    assert len(names) == 5


def test_structure_report_counts_hidden_lower_bricks():
    bp = bp_of([{"kind": "D7", "colour": "khaki"},
                {"kind": "D7", "colour": "khaki", "level": 1, "base": 76.8, "supports": (0,)},
                {"kind": "D2", "colour": "yellow", "level": 2, "base": 153.6, "supports": (1,)},
                {"kind": "D2", "colour": "yellow", "level": 3, "base": 192.0, "supports": (2,)}])
    top_only = scene(sb("y2", x=CX + 1, base=192.0))                     # the cameras see only the top brick
    built = {0: "k1", 1: "k2", 2: "y1", 3: "y2"}
    for m in (None, False):                                               # with perception's match and without
        rep = E.structure_report(bp, top_only, built, match_result={} if m is False else None)
        assert rep["placed"] == 4 and rep["complete"], rep
        assert [p["status"] for p in rep["placements"]] == ["hidden", "hidden", "hidden", "placed"]
    rep = E.structure_report(bp, scene(sb("k1", kind="D7", colour="khaki")), built)
    assert rep["placed"] == 1 and not rep["complete"]                     # nothing above: not counted


# ------------------------------------------------------------------ issue #73 (near miss at 13:17)
def _moves(plan):
    from realarm import plan as P
    norm = P.normalise(plan, CFG["realarm"])
    return [p.pose for p in P.expand(norm["steps"], CFG, fixed_wpr=TL["pr21_wpr"], yaw_on_fixed=True)
            if p.kind == "move" and p.pose is not None]


def _has_1317(plan):
    """The 13:17 move: from about (-200, 350) to about (-190, 540) with the wrist turning on the way."""
    ps = _moves(plan)
    for a, b in zip(ps, ps[1:]):
        if math.hypot(a[0] + 200, a[1] - 350) < 30 and math.hypot(b[0] + 190, b[1] - 540) < 30 \
                and abs(BP.wrap(b[5] - a[5], 360)) > 0.5:
            return True
    return False


def test_wrist_turns_only_in_place_at_the_safe_height():
    T = BP.default_turn_h(CFG)
    assert T == min(300.0, TL["r13_max"])
    rows = [{"id": "a", "kind": "D2", "colour": "yellow", "x": -200.0, "y": 350.0, "yaw": 75.0},
            {"id": "k", "kind": "D7", "colour": "khaki", "x": -60.0, "y": 380.0, "yaw": -30.0}]
    for turn in (-155.0, 90.0, -80.0, 170.0, 45.0):
        spec = {"origin": {"x": -190.0, "y": 540.0, "yaw": 0.0}, "placements": [
            {"kind": "D2", "at": [0, 0], "yaw": turn, "pick": "a"}]}
        old = BP.plan_build(BP.World.from_bricks(rows, CFG), spec)
        new = BP.plan_build(BP.World.from_bricks(rows, CFG, turn_h=T), spec, park=True)
        assert BP.wrist_turn_problems(new, CFG) == [], (turn, BP.wrist_turn_problems(new, CFG))
        assert not _has_1317(new)
        if abs(BP.wrap(turn - 75.0, 180)) > 1:
            assert _has_1317(old) and BP.wrist_turn_problems(old, CFG)   # the old plan had the 13:17 move
        ps = _moves(new)
        z_turn = TL["pr21_z"] + T - 1
        for a, b in zip(ps, ps[1:]):
            dxy, dw = math.hypot(b[0] - a[0], b[1] - a[1]), abs(BP.wrap(b[5] - a[5], 360))
            assert not (dw > 0.5 and dxy > 0.5)                          # never turn while moving across
            if dw > 0.5:
                assert min(a[2], b[2]) >= z_turn                         # turns only at the safe height
            if dxy > 1.0:
                assert min(a[2], b[2]) >= z_turn                         # across only at the safe height
        assert ps[-1][:2] == list(BP.PARK_XY) and abs(BP.wrap(ps[-1][5] - TL["pr21_wpr"][2], 360)) < 0.01
    # a two-brick plan (empty move between transfers) and a re-seat push too
    w = BP.World.from_bricks(rows, CFG, turn_h=T)
    spec = {"origin": {"x": CX, "y": CY, "yaw": 20.0}, "placements": [
        {"kind": "D7", "at": [0, 0], "yaw": 0, "pick": "k"}, {"kind": "D2", "at": [0, 0], "yaw": 0, "pick": "a"}]}
    assert BP.wrist_turn_problems(BP.plan_build(w, spec, park=True), CFG) == []
    seat = BP.plan_seat(BP.World.from_bricks(rows, CFG, turn_h=T), "a", 3.0, park=True)
    assert BP.wrist_turn_problems(seat, CFG) == []


def test_loop_plans_never_turn_the_wrist_on_the_move(tmp_path):
    bricks = [sb("a", x=-200.0, y=350.0, yaw=75.0), sb("b", x=CX + 150, y=CY - 150, yaw=-40.0)]
    cell = StandIn(bricks, err=(0, 0))
    bp = bp_of([{"kind": "D2", "colour": "yellow", "yaw": -80.0}], origin=(-190.0, 540.0, 0.0))
    L.run_build(bp, cell, cell, mode="sim", **_ctx_kw(tmp_path))
    assert cell.plans
    for plan in cell.plans:
        assert BP.wrist_turn_problems(plan, CFG) == [] and not _has_1317(plan)


def test_kithands_refuses_a_plan_that_turns_on_the_move(tmp_path):
    rows = [{"id": "a", "kind": "D2", "colour": "yellow", "x": -200.0, "y": 350.0, "yaw": 75.0}]
    old = BP.plan_build(BP.World.from_bricks(rows, CFG), {"origin": {"x": -190.0, "y": 450.0, "yaw": 0.0},
                                                          "placements": [{"kind": "D2", "at": [0, 0], "yaw": -80}]})
    for mode in ("dry", "real"):
        run, calls = _runner([0, 0, 0])
        h = KitHands(mode, session=M.Session(root=str(tmp_path)), runner=run, say=lambda *a: None)
        r = h.execute(old, "old plan")
        assert not r.ok and "issue #73" in r.reason and calls == []


def test_real_mode_paused_without_the_collision_guard(tmp_path, monkeypatch):
    import importlib.util
    real_find = importlib.util.find_spec
    monkeypatch.setattr(importlib.util, "find_spec",
                        lambda n, *a: None if n.startswith("collide") else real_find(n, *a))
    run, calls = _runner([0, 0, 0])
    h = KitHands("real", session=M.Session(root=str(tmp_path)), runner=run, say=lambda *a: None)
    r = h.execute(_plan(), "step")
    assert not r.ok and r.reason == "refused: " + __import__("buildloop.execute").execute.GUARD_MISSING
    assert calls == [] and not any("--real" in c for c in h.commands)
    assert not h.park().ok and calls == []
    hd = KitHands("dry", session=M.Session(root=str(tmp_path)), runner=run)
    assert hd.execute(_plan(), "step").ok                                  # dry runs still work


def test_real_mode_y_limit_and_park_spot(tmp_path, fake_guard):
    run, calls = _runner([0, 0, 0])
    h = KitHands("real", session=M.Session(root=str(tmp_path)), runner=run, say=lambda *a: None)
    assert h.real_y_max == 500.0
    w = BP.World.from_bricks([{"id": "a", "kind": "D2", "colour": "yellow", "x": CX, "y": CY - 120, "yaw": 0}],
                             CFG, turn_h=BP.default_turn_h(CFG))
    far = BP.plan_move(w, "a", CX, 540.0, 0)
    r = h.execute(far, "far")
    assert not r.ok and "Y 540" in r.reason and calls == []
    assert BP.PARK_XY == (120.0, 440.0) and BP.PARK_H == 300.0               # the team's settled park pose
    assert not h.y_problems(BP.plan_park(CFG))
    # the wall 4x1 and the arch fit at the default origin with every target Y <= 500 (with the learnt-aim margin)
    try:
        from buildloop import goal as G, structures as S
    except ImportError:
        return
    inv = [sb(f"k{i}", kind="D7", colour="khaki", x=CX - 200 + 130 * i, y=CY - 150) for i in range(2)] + \
          [sb(f"y{i}", x=CX + 60 + 130 * i, y=CY - 150) for i in range(3)]
    for text in ("build a wall 4 bricks long", "build an arch"):
        bp = S.design(G.parse(text), inv, KINDS, S.default_limits(CFG))
        assert not bp.problems, (text, bp.problems)
        ys = [E.target_pose(bp, p, KINDS)[1] for p in bp.placements]
        assert max(ys) <= 500.0 - L.REAL_Y_MARGIN, (text, ys)


def test_cup_off_after_an_early_stop_only_after_a_yes(tmp_path, fake_guard):
    run, calls = _runner([0, 0, 3, 0, 0, 0, 0])         # guard, dry, REAL stopped (3), then (yes) cup off
    root = tmp_path / "kit"
    (root / "tools").mkdir(parents=True)
    (root / "tools" / "cup_off.py").write_text("print('cup off')\n")
    h = KitHands("real", session=M.Session(root=str(tmp_path)), runner=run, root=str(root), say=lambda *a: None)
    r = h.execute(_plan(), "one")
    assert not r.ok and r.reason.startswith("REAL run stopped") and h.cup_off_due and h.halted
    n = len(calls)
    r2 = h.execute(_plan(), "two")                       # halted: nothing more is sent, not even a dry run
    assert not r2.ok and r2.reason.startswith("halted") and len(calls) == n and not h.park().ok and len(calls) == n
    assert h.cup_off(lambda q: False) is False and len(calls) == n and h.cup_off_due      # no yes: not run
    assert h.cup_off(lambda q: "cup" in q) is True
    assert calls[-1][0][-1].endswith(os.path.join("tools", "cup_off.py")) and calls[-1][1] is True  # on the console
    assert not h.cup_off_due and "cup off first" in open(h.session.log_path).read()


def _real_hands(tmp_path, real_rc=2):
    """KitHands in real mode with a fake runner: the guard and every dry run pass, every REAL run exits real_rc."""
    calls = []

    def run(cmd, cwd, env, log_path, inherit):
        calls.append(list(cmd))
        return real_rc if "--real" in cmd else 0
    h = KitHands("real", session=M.Session(root=str(tmp_path)), runner=run, say=lambda *a: None)
    return h, calls


def test_a_stopped_real_run_ends_the_session(tmp_path, fake_guard):
    """Review B1: every real run is stopped (deadman let go, exit 2): exactly ONE real run is started."""
    h, calls = _real_hands(tmp_path)
    cell = StandIn([sb("a", x=CX - 150, y=CY - 150), sb("b", x=CX + 150, y=CY - 150)], err=(0, 0))
    yes = []
    out = L.run_build(_tower2(), cell, h, mode="real", confirm=lambda w: yes.append(w) or True,
                      memory=M.Memory(path=None), session=h.session, say=lambda *a: None)
    reals = [c for c in calls if "--real" in c]
    assert len(reals) == 1, calls
    assert out["status"] == "stopped" and not out["ok"] and "stopped" in out["why"]
    assert any("cup" in q for q in yes)                  # the cup-off was offered (and only after a yes)
    # the very first park being stopped ends it too, before any brick
    h2, calls2 = _real_hands(tmp_path)
    out = L.run_build(_tower2(), cell, h2, mode="real", confirm=lambda w: "cup" not in w,
                      memory=M.Memory(path=None), session=M.Session(root=str(tmp_path)), say=lambda *a: None)
    assert len([c for c in calls2 if "--real" in c]) == 1 and out["status"] == "stopped"
    assert not out["results"]                             # it never got to a brick


def test_practice_and_evaluate_stop_on_a_stopped_real_run(tmp_path, fake_guard):
    """Review B2: practice / evaluate with every real run stopped: exactly one real run each."""
    bricks = [sb("y1", x=CX - 140, y=CY - 100), sb("y2", x=CX + 140, y=CY - 100)]
    for fn in ("practice", "evaluate"):
        h, calls = _real_hands(tmp_path)
        cell = StandIn(bricks, err=(0, 0))
        kw = dict(mode="real", confirm=lambda w: True, session=M.Session(root=str(tmp_path)), say=lambda *a: None)
        if fn == "practice":
            r = L.run_practice(cell, h, 5, memory=M.Memory(path=None), **kw)
        else:
            r = L.evaluate_session(cell, h, 3, memory=M.Memory(path=None), **kw)
        assert len([c for c in calls if "--real" in c]) == 1, (fn, calls)
        assert not r["ok"]


def test_session_wide_failure_rule_across_practice_tasks(tmp_path):
    """Review B2: failures in a row count across tasks, so practice stops instead of moving to the next task."""
    cell = StandIn([sb("y1", x=CX - 140, y=CY - 100), sb("y2", x=CX + 140, y=CY - 100)], lift=False)
    cell.free_area = lambda: (CX - 230, CX + 230, CY - 160, CY + 160)
    r = L.run_practice(cell, cell, 6, mode="sim", **_ctx_kw(tmp_path))
    assert not r["ok"] and len(r["results"]) == 3, [(x.placement, x.outcome) for x in r["results"]]


def test_park_to_pick_never_sweeps_through_a_tall_build():
    """Review B3: a 4-brick tower at PR[21] and a loose brick on the far side: every segment of the plan (from
    the park spot, to the park spot) clears the tower by the clearance, the cup and any carried brick included."""
    from realarm import plan as P
    T = BP.default_turn_h(CFG)
    tower = [{"id": f"t{i}", "kind": "D2", "colour": "yellow", "x": CX, "y": CY, "yaw": 0.0, "base": 38.4 * i,
              "fixed": True} for i in range(4)]
    loose = {"id": "far", "kind": "D2", "colour": "yellow", "x": CX - 150, "y": CY + 60, "yaw": 0.0}
    w = BP.World.from_bricks(tower + [loose], CFG, turn_h=T)
    plan = BP.plan_move(w, "far", CX + 180, CY - 40, 0.0, park=True)
    norm = P.normalise(plan, CFG["realarm"])
    prims = P.expand(norm["steps"], CFG, fixed_wpr=TL["pr21_wpr"], yaw_on_fixed=True)
    z0 = w.z_ref
    top = 38.4 * 4 + 6.8
    fp = BP.rect(CX, CY, 0.0, 128.0, 64.0, 21.0 + 10.0)            # tower + cup radius + clearance
    held, pose = False, [BP.PARK_XY[0], BP.PARK_XY[1], z0 + BP.PARK_H]   # starts at the park spot
    for pr in prims:
        if pr.kind == "vacuum":
            held = bool(pr.vacuum)
        if pr.kind != "move" or pr.pose is None:
            continue
        a, b = pose, pr.pose
        for k in range(101):
            t = k / 100.0
            x, y, z = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]))
            if BP._inside((x, y), fp) or (held and BP._inside((x, y), BP.rect(CX, CY, 0.0, 128 + 64, 64 + 64, 31))):
                bottom = z - z0 - (38.4 if held else 0.0)
                assert bottom >= top + 10.0 - 1e-6, (pr.label, round(bottom, 1), top)
        pose = b[:3]
    assert BP.wrist_turn_problems(plan, CFG) == []
    # too tall to carry over safely: refused, with a reason
    big = [{"id": f"t{i}", "kind": "D7", "colour": "khaki", "x": CX, "y": CY, "yaw": 0.0, "base": 76.8 * i,
            "fixed": True} for i in range(6)]
    w = BP.World.from_bricks(big + [loose], CFG, turn_h=T)
    with pytest.raises(BP.BrickPlanError, match="too tall to carry over|needs the cup"):
        BP.plan_move(w, "far", CX + 180, CY - 40, 0.0, park=True)


def test_judge_seat_rule_and_memory_clamp_and_dry_learns_nothing(tmp_path):
    bp = _tower2()
    before = scene(sb("a", x=CX), sb("b", x=CX + 150))
    j = lambda b: E.judge(bp.placements[1], bp, before, scene(sb("a", x=CX), b), None, "b", built={0: "a"})
    assert j(sb("b", x=CX, base=38.4 + 4.0)).outcome == "placed"              # top within 5 mm (team rule)
    assert j(sb("b", x=CX + 2, base=38.4 + 6.8)).outcome == "not_seated"
    assert j(sb("b", x=CX + 12, base=38.4 + 6.8)).outcome == "misplaced"     # off the grid: re-place, no push
    p = tmp_path / "m.json"
    p.write_text(json.dumps({"place": {"D2@0": {"dx": 40.0, "dy": 0.0, "dyaw": 9.0, "press": 40.0, "n": 3}}}))
    c = M.Memory(path=str(p)).place("D2", 0)
    assert c.dx == 10.0 and c.dyaw == 3.0 and c.press == 6.0                  # caps hold on load
    with pytest.raises(BP.BrickPlanError, match="press"):
        BP.World.from_bricks([{"id": "a", "kind": "D2", "x": CX - 120, "y": CY - 80}], CFG).transfer(
            "a", CX, CY, 0.0, press=40.0)
    ctx = L.Ctx(None, None, mode="dry", session=M.Session(root=str(tmp_path)))
    assert ctx.learn is False and ctx.memory.path is None                     # dry runs teach nothing


def test_execute_event_has_the_real_run_folder(tmp_path, fake_guard):
    root = tmp_path / "kit"
    (root / "runs" / "realarm").mkdir(parents=True)

    def run(cmd, cwd, env, log_path, inherit):
        if "--real" in cmd:
            (root / "runs" / "realarm" / "20261205_140000_real").mkdir()
        return 0
    sess = M.Session(root=str(tmp_path))
    h = KitHands("real", session=sess, runner=run, root=str(root), say=lambda *a: None)
    cell = StandIn([sb("a", x=CX - 150, y=CY - 150)], err=(0, 0))
    ctx = L.Ctx(cell, h, mode="real", session=sess, memory=M.Memory(path=None))
    L.hands_execute(ctx, _plan(), "one")
    ev = [e for e in sess.read_events() if e["kind"] == "execute"][-1]
    assert ev["run_dir"].endswith("20261205_140000_real") and ev["ok"]
