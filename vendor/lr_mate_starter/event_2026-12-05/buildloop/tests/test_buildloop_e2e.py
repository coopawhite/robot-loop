"""buildloop end to end (sim agent, 5 Dec): the whole loop - words -> goal -> blueprint -> looks -> plans ->
pretend cell -> judge -> memory - against buildloop.simworld.SimCell.  No controller, no camera, no real run.

    cd /home/claude/kit && python3 -m pytest -q tests/test_buildloop_e2e.py

Tests that need a module another agent has not written yet are skipped with the module's name as the reason.
"""
from __future__ import annotations

import importlib
import json
import math
import os
import subprocess
import sys
import tempfile

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from buildloop.simworld import SimCell  # noqa: E402
from realarm import brickplan as BP  # noqa: E402
from realarm import config as C  # noqa: E402

CFG = C.load()
FOUR = [("D7", "khaki"), ("D7", "khaki"), ("D2", "yellow"), ("D2", "yellow")]


def need(mod: str, *names: str):
    """Import buildloop.<mod> (and check it has names), else skip with a plain reason."""
    try:
        m = importlib.import_module(f"buildloop.{mod}")
    except ImportError as e:
        pytest.skip(f"buildloop/{mod}.py is not there yet ({e})")
    for n in names:
        if not hasattr(m, n):
            pytest.skip(f"buildloop/{mod}.py has no {n} yet")
    return m


def world_of(cell: SimCell) -> BP.World:
    """What brickplan would plan with after one look at the cell."""
    scene = need("scene", "scene_to_find")
    return BP.World.from_find(scene.scene_to_find(cell.look("plan")), CFG, s2r=cell.s2r)


# =========================================================================== the pretend cell's own rules
def test_sim_stack_with_robot_error_sits_on_studs_and_press_seats_it():
    cell = SimCell(seed=1)
    x, y = cell.tl["pr21_xy"]
    cell.add("D2", "yellow", x, y, 0.0)
    cell.add("D2", "yellow", x - 150, y - 120, 0.0)
    r = cell.run_plan(BP.plan_stack(world_of(cell), "yellow_D2_2", "yellow_D2_1"))
    assert r.ok, r.reason
    top = cell.get("yellow_D2_2")
    assert top.state == "not_seated" and abs(top.base - (38.4 + 6.8)) < 0.01, top.as_dict()
    assert cell.events_of("not_seated")
    assert cell.press("yellow_D2_2") and top.state == "ok" and abs(top.base - 38.4) < 0.01
    assert math.hypot(top.x - x, top.y - y) < 0.1                      # snapped onto the studs below


def test_sim_without_robot_error_seats_and_lands_where_asked():
    cell = SimCell(seed=2, robot_err=(0, 0, 0), noise_mm=0.3)
    x, y = cell.tl["pr21_xy"]
    cell.add("D7", "khaki", x, y, 0.0)
    cell.add("D2", "yellow", x - 150, y - 120, 30.0)
    cell.run_plan(BP.plan_stack(world_of(cell), "yellow_D2_1", "khaki_D7_1"))
    b = cell.get("yellow_D2_1")
    assert b.state == "ok" and b.seated and abs(b.base - 76.8) < 0.01, b.as_dict()
    sc = cell.look()
    assert [s.id for s in sc.bricks] == ["yellow_D2_1"]                 # the lower brick is hidden, like the cameras


def test_sim_seal_failure_and_drop_in_carry():
    cell = SimCell(seed=3, seal_p=0.0)
    x, y = cell.tl["pr21_xy"]
    cell.add("D2", "yellow", x - 150, y - 120, 0.0)
    cell.run_plan(BP.plan_move(world_of(cell), "yellow_D2_1", x, y, 0.0))
    b = cell.get("yellow_D2_1")
    assert cell.events_of("not_lifted") and math.hypot(b.x - (x - 150), b.y - (y - 120)) < 0.01
    cell = SimCell(seed=3, drop_p=1.0)
    cell.add("D2", "yellow", x - 150, y - 120, 0.0)
    cell.run_plan(BP.plan_move(world_of(cell), "yellow_D2_1", x, y, 0.0))
    assert cell.events_of("dropped") and cell.get("yellow_D2_1").state == "dropped"


def test_sim_low_carry_knocks_a_built_brick():
    cell = SimCell(seed=4, robot_err=(0, 0, 0))
    x, y = cell.tl["pr21_xy"]
    cell.add("D7", "khaki", x, y, 0.0)
    cell.add("D2", "yellow", x - 160, y, 90.0)
    z = cell.sheet_z
    # hand-made plan: carry the D2 straight through the D7 at 20 mm (brickplan would never do this)
    plan = {"name": "low carry", "source": "hand", "steps": [
        {"op": "pick", "xyz_mm": [x - 160, y, z + 38.4 - 15], "yaw_deg": 0, "approach_mm": 40, "retreat_mm": 10},
        {"op": "place", "xyz_mm": [x + 160, y, z + 38.4 - 14], "yaw_deg": 0, "approach_mm": 10, "retreat_mm": 60}]}
    before = (cell.get("khaki_D7_1").x, cell.get("khaki_D7_1").y)
    r = cell.run_plan(plan)
    assert r.ok, r.reason
    k = cell.events_of("knocked")
    assert k and k[0]["brick"] == "khaki_D7_1", cell.events
    after = cell.get("khaki_D7_1")
    assert math.hypot(after.x - before[0], after.y - before[1]) > 2.0


def test_sim_cup_driven_past_its_plunger_is_a_crash():
    cell = SimCell(seed=6)
    x, y = cell.tl["pr21_xy"]
    cell.add("D7", "khaki", x, y, 0.0)
    plan = {"name": "too deep", "source": "hand", "steps": [
        {"op": "move", "xyz_mm": [x, y, cell.sheet_z + 120.0]},
        {"op": "move", "xyz_mm": [x, y, cell.sheet_z + 30.0]}]}            # 47 mm into a 76.8 mm top
    cell.run_plan(plan)
    assert cell.events_of("crash") and cell.events_of("crash")[0]["brick"] == "khaki_D7_1"


def test_sim_refuses_a_plan_outside_touch_box_before_moving():
    cell = SimCell(seed=5)
    x, y = cell.tl["pr21_xy"]
    cell.add("D2", "yellow", x, y, 0.0)
    plan = {"name": "bad", "source": "hand", "steps": [{"op": "move", "xyz_mm": [400.0, 0.0, cell.sheet_z + 100]}]}
    snap = cell.snapshot()
    r = cell.run_plan(plan)
    assert not r.ok and ("nothing" in r.reason.lower() or "refused" in r.reason.lower()), r
    assert cell.snapshot() == snap


def test_sim_scatter_is_on_the_sheet_inside_touch_and_reproducible():
    a, b = SimCell(seed=7), SimCell(seed=7)
    a.scatter(FOUR, seed=11)
    b.scatter(FOUR, seed=11)
    assert a.snapshot() == b.snapshot()
    x0, x1, y0, y1 = a.free_area(0.0)
    for br in a.bricks:
        for px, py in br.footprint():
            assert x0 - 0.01 <= px <= x1 + 0.01 and y0 - 0.01 <= py <= y1 + 0.01
    for i, p in enumerate(a.bricks):
        for q in a.bricks[i + 1:]:
            assert BP.overlap_area(p.footprint(), q.footprint()) == 0.0


# =========================================================================== the whole loop on the pretend cell
class Run:
    """One session on a SimCell: temp session folder and memory, everything said is kept."""

    def __init__(self, cell: SimCell, mode: str = "sim", memory=None, tmp=None):
        mem_mod = need("memory", "Memory", "Session")
        ex = need("execute", "KitHands")
        self.tmp = tmp or tempfile.mkdtemp(prefix="buildloop_e2e_")
        self.cell = cell
        self.said = []
        self.session = mem_mod.Session(name="s", root=self.tmp)
        self.memory = memory if memory is not None else mem_mod.Memory(path=os.path.join(self.tmp, "memory.json"))
        self.hands = ex.KitHands(mode=mode, session=self.session, sim=cell if mode == "sim" else None,
                                 say=self.said.append)
        self.mode = mode

    def build(self, text, **kw):
        loop = need("loop", "run_build")
        return loop.run_build(text, self.cell, self.hands, mode=self.mode, memory=self.memory, session=self.session,
                              say=self.said.append, **kw)

    def practice(self, n, **kw):
        loop = need("loop", "run_practice")
        return loop.run_practice(self.cell, self.hands, n=n, mode=self.mode, memory=self.memory,
                                 session=self.session, say=self.said.append, **kw)

    def text(self):
        return "\n".join(str(s) for s in self.said)


def truth_problems(cell: SimCell, bp, xy_tol: float = 5.5) -> list:
    """Placements the TRUE world does not have: right kind, within xy_tol of the target, at the right height,
    pushed down on its studs."""
    ev = need("evaluate", "target_pose")
    probs, used = [], set()
    for p in bp.placements:
        tx, ty, tyaw, ttop = ev.target_pose(bp, p)
        cands = [b for b in cell.bricks if b.kind == p.kind and b.id not in used
                 and (p.colour is None or b.colour == p.colour)]
        best = min(cands, key=lambda b: (abs(b.base - p.base) > 1.0 and abs(b.base - p.base - 6.8) > 1.0,
                                         math.hypot(b.x - tx, b.y - ty)), default=None)
        if best is None:
            probs.append(f"placement {p.index}: no {p.colour} {p.kind} at all")
            continue
        d = math.hypot(best.x - tx, best.y - ty)
        if d > xy_tol or abs(best.base - p.base) > 1.0 or not best.seated or best.state != "ok":
            probs.append(f"placement {p.index}: {best.id} {d:.1f} mm off, base {best.base:.1f} (want {p.base:.1f}), "
                         f"{best.state}")
        used.add(best.id)
    return probs


def first_attempts(results):
    out = {}
    for r in results:
        out.setdefault(r.placement, r)
    return out


def attempts(results):
    n = {}
    for r in results:
        n[r.placement] = n.get(r.placement, 0) + 1
    return n


def test_tower_of_4_with_robot_error_builds_and_learns_the_offset():
    cell = SimCell(seed=4)                                        # robot error (6, -4, 1.5 deg) on
    cell.scatter(FOUR, seed=4)
    run = Run(cell)
    out = run.build("build a tower 4 bricks high")
    assert out["ok"] and out["status"] == "built", (out["why"], run.text())
    bp = out["blueprint"]
    assert len(bp.placements) == 4 and out["report"]["complete"], out["report"]
    assert not truth_problems(cell, bp), truth_problems(cell, bp)
    # the memory learnt the arm's error: its correction points the other way to the injected (6, -4)
    c = run.memory.place("D7", 0)
    assert c.dx * 6 + c.dy * -4 < 0 and math.hypot(c.dx, c.dy) > 3.0, c
    # ... so the second brick of the same kind went down better first time, with fewer tries
    fa, n = first_attempts(out["results"]), attempts(out["results"])
    assert fa[1].err_xy is not None and fa[1].err_xy < 0.5 * fa[0].err_xy, (fa[0], fa[1])
    assert n[1] < n[0], n
    assert not cell.events_of("crash"), cell.events_of("crash")



def test_wall_of_4():
    cell = SimCell(seed=1)
    origin = (-189.5, 545.0, 0.0)                                 # along the far edge of the sheet
    cell.scatter(FOUR, seed=1, keep_clear=None, avoid=[(origin[0], origin[1], 0.0, 540.0, 84.0)])
    run = Run(cell)
    out = run.build("build a wall 4 bricks long", origin=origin)
    assert out["ok"], (out["why"], run.text())
    bp = out["blueprint"]
    assert bp.goal.shape == "wall" and len(bp.placements) == 4
    assert not truth_problems(cell, bp), truth_problems(cell, bp)
    assert not cell.events_of("crash"), cell.events_of("crash")



def test_arch_of_3():
    cell = SimCell(seed=2)
    origin = (-189.5, 540.0, 0.0)
    cell.scatter(FOUR[:3], seed=2, keep_clear=None, avoid=[(origin[0], origin[1], 0.0, 350.0, 90.0)])
    run = Run(cell)
    out = run.build("build an arch", origin=origin)
    assert out["ok"], (out["why"], run.text())
    bp = out["blueprint"]
    assert bp.goal.shape == "arch" and len(bp.placements) == 3
    lintel = [p for p in bp.placements if p.level == 1]
    assert len(lintel) == 1 and len(lintel[0].supports) == 2
    assert not truth_problems(cell, bp), truth_problems(cell, bp)
    assert not cell.events_of("crash"), cell.events_of("crash")



class KnockingCell(SimCell):
    """Bumps a built brick 14 mm sideways while the arm runs plan number `at` (as if the arm clipped it)."""

    def __init__(self, *a, at: int = 3, who: str = "", **kw):
        super().__init__(*a, **kw)
        self.knock_at, self.knock_who, self.knocked_id = at, who, None

    def run_plan(self, plan, label=""):
        if self.n_plans + 1 == self.knock_at and self.knocked_id is None:
            b = self.get(self.knock_who) if self.knock_who else max(
                (o for o in self.bricks if o.base > 0.5 or o.top > 70), key=lambda o: o.top)
            for o in [b] + self._above(b):
                o.x += 14.0
            b.seated, b.state = (b.base < 0.5) or False, ("ok" if b.base < 0.5 else "tilted")
            self.knocked_id = b.id
            self.events.append({"what": "test_knock", "brick": b.id, "plan": self.n_plans + 1})
        return super().run_plan(plan, label)


def test_knocked_brick_mid_build_is_found_and_repaired_or_stops_in_words():
    """A wall of 3: while the arm puts the 3rd brick down, the 1st one gets bumped 14 mm (still in view)."""
    origin = (-189.5, 545.0, 0.0)
    cell = KnockingCell(seed=3, robot_err=(0, 0, 0), at=3, who="")
    cell.scatter(FOUR[:3], seed=3, keep_clear=None, avoid=[(origin[0], origin[1], 0.0, 420.0, 84.0)])
    run = Run(cell)

    def note_first(plan, label="", _orig=cell.run_plan):
        if not cell.knock_who and cell.events_of("placed"):
            cell.knock_who = cell.events_of("placed")[0]["brick"]      # the wall's first brick
        return _orig(plan, label)
    cell.run_plan = note_first
    out = run.build("build a wall 3 bricks long", origin=origin)
    assert cell.knocked_id, "the test did not get to knock anything"
    outcomes = [r.outcome for r in out["results"]]
    assert "knocked" in outcomes, (outcomes, run.text())
    if out["ok"]:                                                 # repaired: the TRUE wall must be right
        assert not truth_problems(cell, out["blueprint"]), truth_problems(cell, out["blueprint"])
    else:                                                         # or stopped, saying why in words
        assert out["status"] == "stopped" and len(out["why"]) > 10, out


def test_knocked_support_under_the_new_brick_never_ends_in_a_false_success():
    """Tower of 3: the brick it is about to stack on is bumped 14 mm during the step, then covered by the new
    brick (the cameras can't see it any more).  Repaired or stopped, but never 'built' with a wrong tower."""
    cell = KnockingCell(seed=3, robot_err=(0, 0, 0), at=3, who="")
    cell.scatter([("D7", "khaki"), ("D2", "yellow"), ("D2", "yellow")], seed=3)
    run = Run(cell)
    out = run.build("build a tower 3 bricks high")
    assert cell.knocked_id
    if out["ok"]:
        assert not truth_problems(cell, out["blueprint"]), (truth_problems(cell, out["blueprint"]), run.text())
    else:
        assert out["status"] == "stopped" and len(out["why"]) > 10, out


def test_knock_between_steps_is_not_built_on_silently():
    """Someone bumps the built base between two steps (no arm move): the loop must not finish on top of it."""
    cell = SimCell(seed=5, robot_err=(0, 0, 0))
    cell.scatter([("D7", "khaki"), ("D2", "yellow"), ("D2", "yellow")], seed=5)
    run = Run(cell)
    real_run = cell.run_plan
    state = {"n": 0}

    def bump_after_second(plan, label=""):
        r = real_run(plan, label)
        state["n"] += 1
        if state["n"] == 2:                                       # the 2nd brick is on: shove the whole stack
            base = min((b for b in cell.bricks if b.top > 70 and b.base < 0.5), key=lambda b: b.base)
            for o in [base] + cell._above(base):
                o.x -= 15.0
        return r
    cell.run_plan = bump_after_second
    out = run.build("build a tower 3 bricks high")
    if out["ok"]:
        assert not truth_problems(cell, out["blueprint"]), (truth_problems(cell, out["blueprint"]), run.text())
    else:
        assert len(out["why"]) > 10, out


def test_not_seated_brick_gets_the_reseat_push():
    # the studs only pull a brick in from 3 mm here, and the arm is 4 mm off: on the sheet that is "placed"
    # (within 5 mm), on another brick it sits on its studs; learning is off so it happens every time
    cell = SimCell(seed=6, robot_err=(4.0, 0.0, 0.0), noise_mm=0.2, noise_deg=0.1, self_align_mm=3.0)
    cell.scatter([("D2", "yellow"), ("D2", "yellow")], seed=6)
    run = Run(cell)
    out = run.build("build a tower 2 bricks high", learn=False)
    outcomes = [r.outcome for r in out["results"]]
    assert "not_seated" in outcomes, (outcomes, run.text())
    labels = [r["label"] for r in cell.runs]
    assert any("seat" in l for l in labels), labels
    assert any(e["what"] == "pressed" and e.get("seated") for e in cell.events), cell.events
    assert out["ok"], (out["why"], run.text())
    assert not truth_problems(cell, out["blueprint"]), truth_problems(cell, out["blueprint"])
    assert not cell.events_of("crash"), cell.events_of("crash")



@pytest.mark.parametrize("text,kinds,word", [
    ("build a tower 8 bricks high", [("D7", "khaki")] * 8, "500"),   # 8 bricks, but 614 mm: R[13] stops at 500
    ("build a tower 6 bricks high", FOUR, ""),                    # only 4 bricks
    ("build a wall 8 bricks long", FOUR, ""),                     # only 4 bricks
])
def test_infeasible_requests_are_refused_before_anything_moves(text, kinds, word):
    cell = SimCell(seed=7)
    for i, (k, c) in enumerate(kinds):                            # a neat row of bricks (the sheet is too small
        cell.add(k, c, -360.0 + 85.0 * (i % 5), 330.0 + 75.0 * (i // 5), 90.0)   # for 8 scattered ones)
    snap = cell.snapshot()
    run = Run(cell)
    out = run.build(text)
    assert not out["ok"] and out["status"] == "refused", out
    assert out["why"] and len(out["why"]) > 15, out
    if word:
        assert word in out["why"].lower(), out["why"]
    assert cell.n_plans == 0, [r["label"] for r in cell.runs]     # no plan reached the (pretend) arm
    assert cell.snapshot() == snap


def test_practice_reduces_placement_error():
    cell = SimCell(seed=1)
    cell.scatter(FOUR, seed=1)
    run = Run(cell)
    out = run.practice(10, seed=1)
    errs = [r.err_xy for r in out["results"] if r.err_xy is not None and r.attempt == 1
            and r.outcome in ("placed", "misplaced", "not_seated")]
    assert len(out["tasks"]) >= 8 and len(errs) >= 6, out["tasks"]
    late = sum(errs[-3:]) / 3                                     # the first one had no correction at all
    assert late < 0.6 * errs[0] and late < 4.0, (errs, run.text())
    assert run.memory.version >= 1 and run.memory.places, run.memory.places


def test_pixels_mode_tower_of_2_with_synth_pictures_and_real_find():
    need("scene", "PoleEyes")
    cell = SimCell(seed=8, eyes="pixels")
    cell.scatter([("D2", "yellow"), ("D2", "yellow")], seed=8)
    run = Run(cell)
    out = run.build("build a tower 2 bricks high")
    assert cell._pole_eyes, f"perception's PoleEyes was not used: {getattr(cell, '_pole_eyes_error', '')}"
    assert cell.looks >= 3
    assert out["ok"], (out["why"], run.text())
    assert not truth_problems(cell, out["blueprint"]), truth_problems(cell, out["blueprint"])
    assert not cell.events_of("crash"), cell.events_of("crash")



def _guard_subprocess(monkeypatch):
    """Every way of starting a program fails the test if '--real' is in it; returns the list of commands."""
    seen = []

    def check(cmd):
        words = cmd if isinstance(cmd, (list, tuple)) else [str(cmd)]
        flat = " ".join(str(w) for w in words)
        seen.append(flat)
        if "--real" in flat:
            pytest.fail(f"a real run was started in a sim / dry test: {flat}")

    real_popen = subprocess.Popen

    class GuardPopen(real_popen):
        def __init__(self, args, *a, **kw):
            check(args)
            super().__init__(args, *a, **kw)

    def wrap(fn):
        def inner(*a, **kw):
            check(a[0] if a else kw.get("args"))
            return fn(*a, **kw)
        return inner
    monkeypatch.setattr(subprocess, "Popen", GuardPopen)
    for name in ("call", "run", "check_call", "check_output"):
        monkeypatch.setattr(subprocess, name, wrap(getattr(subprocess, name)))
    monkeypatch.setattr(os, "system", wrap(os.system))
    return seen


def test_safety_no_real_run_in_sim_or_dry_mode(monkeypatch):
    seen = _guard_subprocess(monkeypatch)
    # sim: the pretend cell does everything, no program is started at all
    cell = SimCell(seed=9)
    cell.scatter([("D2", "yellow"), ("D2", "yellow")], seed=9)
    run = Run(cell)
    out = run.build("build a tower 2 bricks high")
    assert out["ok"], out["why"]
    assert not [c for c in seen if "realarm" in c], seen
    assert not run.hands.commands, run.hands.commands
    # dry: every plan goes through `python -m realarm dryrun` on the pretend controller, never `run --real`
    cell = SimCell(seed=9)
    cell.scatter([("D2", "yellow"), ("D2", "yellow")], seed=9)
    run = Run(cell, mode="dry")
    out = run.build("build a tower 2 bricks high")
    cmds = [" ".join(map(str, c)) for c in run.hands.commands]
    assert cmds and all(" dryrun " in c and "--real" not in c for c in cmds), cmds
    assert any("realarm dryrun" in c for c in seen), seen
    assert out["status"] in ("built", "stopped"), out


def test_pixels_mode_tower_of_3_above_160_mm():
    need("scene", "PoleEyes")
    cell = SimCell(seed=3, eyes="pixels")
    cell.scatter([("D7", "khaki"), ("D7", "khaki"), ("D2", "yellow")], seed=3)
    run = Run(cell)
    out = run.build("build a tower 3 bricks high")
    assert not cell.events_of("crash") and not cell.events_of("fell"), cell.events
    assert out["ok"], (out["why"], run.text())
    assert not truth_problems(cell, out["blueprint"]), truth_problems(cell, out["blueprint"])
