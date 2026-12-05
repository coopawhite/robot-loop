"""Tests for collide/guard.py and its hooks in realarm (agent GUARD).  Run:  python -m pytest tests_collide/test_guard.py -q

Everything runs on the PRETEND controller (realarm/pretend.py) or offline.  Nothing here can reach the real arm:
the real-run tests inject a robot factory pointing at the pretend controller on 127.0.0.1 (as tests/test_realarm.py
does), and the gates refuse any other address.  time.sleep is never patched globally.
"""
from __future__ import annotations

import copy
import json
import os
import re
import sys
import tempfile
import time

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

from collide import guard as GD                     # noqa: E402
from collide import model as M                      # noqa: E402
from collide.types import Event, Obstacle, World    # noqa: E402
from realarm import config as C                     # noqa: E402
from realarm import gates as G                      # noqa: E402
from realarm.validate import validate               # noqa: E402

CFG = C.load()
DATA = os.path.join(ROOT, "tests_collide", "data", "step7")
TMP = tempfile.mkdtemp(prefix="test_guard_")


def _step7():
    plan = json.load(open(os.path.join(DATA, "plan.json")))
    log = [json.loads(l) for l in open(os.path.join(DATA, "log.jsonl"))]
    live = [e for e in log if e["kind"] == "live_precheck"][0]["pose"]
    sends = [e for e in log if e["kind"] == "send"]
    return plan, live, sends


def _plan_file(plan, name):
    d = dict(plan, _nonce=time.time_ns())
    p = os.path.join(TMP, f"{name}_{time.time_ns()}.json")
    with open(p, "w") as f:
        json.dump(d, f)
    return p


# ------------------------------------------------------------------ 13:17 near miss (brick shuffle step 7)
def test_step7_replay_is_refused_because_of_the_handrail():
    """The real step 7 (log of the 13:17 run) from the live pre-check pose, through validate (= every dry run and
    pre-check), with RAIL's measured handrail and tool.  The place hover is refused for its 155 deg wrist turn low
    down; the planned straight rise to 300 mm is refused because it drives the wrist camera up into the handrail
    (the camera was under it).  The handrail alone refuses the plan (turn rule on warn); without the handrail
    that rise passes."""
    plan, live, sends = _step7()
    rep = validate(plan, CFG, profile="touch", start_pose=live)
    assert not rep["ok"]
    moves = [r for r in rep["prims"] if r["kind"] == "move"]
    hover = [r for r in moves if r["label"].startswith("place: hover")][0]
    up = [r for r in moves if "straight up to 300" in r["label"]][0]
    assert hover["pose"][:2] == sends[3]["target"][:2]                    # the same move the log sent as step 5
    assert any(re.search(r"wrist turns 155 deg", p) for p in hover["problems"]), hover["problems"]
    assert any("wrist camera" in p and "trolley handrail" in p for p in up["problems"]), up["problems"]
    assert "PLACEHOLDER" not in " ".join(up["problems"])
    picks = [r for r in moves if r["label"].startswith("pick")]
    assert all(r["ok"] for r in picks), [r["problems"] for r in picks]   # the arm did those for real, fine
    g = GD.load_cfg(GD.settings_block(CFG))
    g["wrist_turn"]["policy"] = "warn"
    res = GD.static_check(rep["prims"], CFG, start_pose=live, gcfg=g)
    assert not res["ok"] and not res["per_row"][up["i"]]["ok"] and res["per_row"][hover["i"]]["ok"]
    for r in g["rails"]:
        r["enabled"] = False
    res = GD.static_check(rep["prims"], CFG, start_pose=live, gcfg=g)
    assert res["per_row"][up["i"]]["ok"], res["per_row"][up["i"]]["problems"]


def test_step7_dry_run_fails_and_the_real_run_is_refused_before_any_register_write():
    from realarm.core import dryrun
    from realarm.pretend import PretendController
    plan, live, _ = _step7()
    pf = _plan_file(plan, "step7")
    r = dryrun(pf, CFG, out=lambda *a: None, skip_sim=True)
    assert not r["ok"] and "collision model" in r["reason"] and "handrail" in r["reason"], r["reason"]
    assert r["pretend"]["completed"] == 0                                 # nothing ran on the pretend controller
    with PretendController(CFG) as pc:
        cnt = _Counting(pc.link())
        before = pc.link().state()["pose"]
        e = _refused(lambda: _pretend_real(pf, pc=pc, robot=cnt), "validate")
        assert "handrail" in e.text
        assert cnt.writes == [] and cnt.moves == 0 and pc.link().state()["pose"] == before


def test_wrist_turn_rule():
    g = GD.Guard(CFG)
    w = World(obstacles=list(g.static))
    a = [-200.0, 330.0, 80.0, 75.0]
    assert not g.check(a, [-190.0, 350.0, 80.0, -80.0], w).ok              # 155 deg low down: refused
    assert any("wrist turns 155" in p for p in g.check(a, [-190.0, 350.0, 80.0, -80.0], w).problems)
    assert g.check([-200.0, 330.0, 300.0, 75.0], [-190.0, 350.0, 300.0, -80.0], w).ok   # high up: fine
    assert g.check(a, [-190.0, 350.0, 80.0, -10.0], w).ok                 # 85 deg: fine


def test_rail_from_config_and_bar_ends():
    g = GD.load_cfg({})
    rails = GD.rail_obstacles(g)
    tube = [o for o in rails if o.label.startswith("trolley handrail")]
    clamp = [o for o in rails if o.label == "handrail clamp"]
    assert len(tube) == 8 and len(clamp) == 1 and all(o.kind == "rail" for o in rails)
    assert min(o.x - o.size[0] / 2 for o in tube) < -559 and max(o.x + o.size[0] / 2 for o in tube) > 209
    # RAIL: axis h 342.4 at X -304, 347.7 at X -44, dia 31.1; +-6 mm, 40 mm more below (the flat bar under it)
    seg = [o for o in tube if o.x - o.size[0] / 2 <= -304 <= o.x + o.size[0] / 2][0]
    assert seg.h0 <= 342.4 - 15.55 - 6 - 40 and seg.h1 >= 342.4 + 15.55 + 6
    assert seg.h1 - seg.h0 < 31.1 + 12 + 40 + 5                                  # a segment, not the whole slope
    assert 690 < seg.y < 715 and abs(seg.size[1] - (31.1 + 10)) < 1e-6
    tl = GD.Guard(CFG, g).geoms
    assert len(tl) == 1 and tl[0][1]["bar_yaw_world_deg"] == -174.2 and tl[0][1]["camera"]["u"] == 210.0
    assert M.TOOL_GEOM["camera"]["u"] == 60.0 and M.TOOL_GEOM["bar_yaw_world_deg"] == 0.0   # model.py untouched
    g2 = copy.deepcopy(g)
    g2["check_both_bar_ends"] = True
    assert [round(t, 3) for t, _ in GD.Guard(CFG, g2).geoms] == [-174.2, 5.8]
    g2["rails"] = [{"p0": [-500, 700], "p1": [100, 650], "top_h0": 200, "top_h1": 160, "under_h": 120, "dia": 30,
                    "label": "rail M", "uprights": [{"x": -500, "y": 700, "size": [30, 30], "h": [-5, 200]}]}]
    ro = [o for o in GD.Guard(CFG, g2).static if o.kind == "rail"]
    assert [o.label for o in ro] == ["rail M", "rail M upright 1"]
    assert ro[0].h1 == 200 and ro[0].h0 == 120 and abs(ro[0].yaw_deg - np.degrees(np.arctan2(-50, 600))) < 1e-6
    assert (ro[1].h0, ro[1].h1, ro[1].size) == (-5.0, 200.0, (30.0, 30.0))


def test_straight_up_moves_are_swept_like_any_other():
    """13:17 + RAIL: with the wrist at -80 over (-190, 540) the camera hangs under the handrail.  A straight rise
    is swept like any move: refused part-way up, where the camera meets the rail; a short rise is fine."""
    gd = GD.Guard(CFG)
    w = World(obstacles=list(gd.static))
    m = gd.check([-190.0, 540.0, 88.3, -80.0], [-190.0, 540.0, 300.0, -80.0], w)
    assert not m.ok and any("wrist camera" in p and "handrail" in p for p in m.problems), m.problems
    s = min(h.s for h in m.hits if "handrail" in h.obstacle)
    assert 0.2 < s < 1.0                                       # met part-way up, not at the start
    assert gd.check([-190.0, 540.0, 88.3, -80.0], [-190.0, 540.0, 120.0, -80.0], w).ok


def test_proof_hash_ignores_the_collide_block():
    st = C.load_settings()
    a = C.cfg_hash(C.load(settings={k: v for k, v in st.items() if k != "collide"}))
    st2 = copy.deepcopy(st)
    st2["collide"] = {"enabled": True, "cameras": False}
    assert C.cfg_hash(C.load()) == a == C.cfg_hash(C.load(settings=st2))


# ------------------------------------------------------------------ helpers for the pretend real runs
class _Counting:
    """Wraps the pretend controller's link: counts target-register writes and moves (R[10] = 0 from halt() is
    the only write allowed before a move)."""

    def __init__(self, robot, dz=None):
        self._r = robot
        self._dz = C.touch_limits(CFG).get("real_z_offset", 0.0) if dz is None else dz
        self.writes, self.moves = [], 0

    def state(self):
        st = dict(self._r.state())
        p = list(st["pose"])
        p[2] += self._dz
        st["pose"] = p
        return st

    def _get(self, path):
        txt = self._r._get(path)
        if "POSREG" in path:
            txt = re.sub(r"(Z:\s*)(-?[\d.]+)", lambda m: f"{m.group(1)}{float(m.group(2)) + self._dz:.3f}", txt)
        return txt

    def _write_reg(self, n, v):
        if not (n == 10 and float(v) == 0.0):
            self.writes.append((n, v))
        return self._r._write_reg(n, v)

    def move_linear(self, *a, **k):
        self.moves += 1
        return self._r.move_linear(*a, **k)

    def __getattr__(self, name):
        return getattr(self._r, name)


def _pretend_real(pf, read=lambda s: "run on robot", pc=None, robot=None, cfg=None, out=None, **kw):
    from realarm.core import real_run
    cfg = cfg or CFG
    return real_run(pf, "pretend", cfg=cfg, out=out or (lambda *a: None), read=read, env={}, isatty=lambda: True,
                    robot_factory=(lambda: robot) if robot is not None else None, **kw)


def _refused(fn, gate):
    try:
        fn()
    except G.GateRefused as e:
        assert e.gate == gate, (e.gate, e.text)
        return e
    raise AssertionError(f"gate {gate} did not refuse")


# ------------------------------------------------------------------ the guard inside run_prims, on the pretend controller
Z = C.touch_limits(CFG)["pr21_z"]
CFG0 = copy.deepcopy(CFG)
CFG0["realarm"]["collide"] = {"static_check": False}      # isolate the live guard from the validation check
POLE_PLAN = {"name": "through pole A", "source": "test", "steps": [
    {"op": "move", "xyz_mm": [40.0, 726.0, Z + 250.0], "yaw_deg": 0.0, "note": "into pole A"},
    {"op": "move", "xyz_mm": [-150.0, 500.0, Z + 250.0], "yaw_deg": 0.0}]}
CLEAR_PLAN = {"name": "clear", "source": "test", "steps": [
    {"op": "move", "xyz_mm": [-189.0, 474.0, Z + 200.0], "yaw_deg": 0.0},
    {"op": "move", "xyz_mm": [-250.0, 400.0, Z + 150.0], "yaw_deg": 20.0},
    {"op": "move", "xyz_mm": [-150.0, 450.0, Z + 200.0], "yaw_deg": 0.0}]}
TOWER = Obstacle("tower", -150.0, 330.0, (128.0, 64.0), 0.0, 60.0, yaw_deg=90.0, label="tower (test)", source="carve")
BRICK_PLAN = {"name": "brick past a tower", "source": "test", "steps": [
    {"op": "move", "xyz_mm": [-300.0, 330.0, Z + 150.0], "yaw_deg": 0.0},
    {"op": "pick", "xyz_mm": [-300.0, 330.0, Z + 28.4], "yaw_deg": 0.0, "approach_mm": 50.0, "retreat_mm": 60.0,
     "part": "yellow_2x4"},
    {"op": "place", "xyz_mm": [0.0, 330.0, Z + 29.4], "yaw_deg": 0.0, "approach_mm": 50.0, "retreat_mm": 60.0,
     "part": "yellow_2x4"}]}


def _run_pretend(plan, name, guard_obj=None, guard=False, cfg=None):
    """dry run (proof) then the real-run path on the pretend controller; returns (result, counter, log events)."""
    from realarm.core import dryrun
    from realarm.pretend import PretendController
    from realarm.runlog import read as rd
    cfg = cfg or CFG0
    pf = _plan_file(plan, name)
    d = dryrun(pf, cfg, out=lambda *a: None, skip_sim=True)
    assert d["ok"], d["reason"]
    with PretendController(cfg) as pc:
        cnt = _Counting(pc.link())
        r = _pretend_real(pf, pc=pc, robot=cnt, cfg=cfg, guard=guard, guard_obj=guard_obj, vacuum="none")
    ev = rd(os.path.join(r["folder"], "log.jsonl"))
    return r, cnt, ev


def test_pole_plan_refused_before_any_register_write_with_the_guard_and_runs_without():
    r, cnt, ev = _run_pretend(POLE_PLAN, "pole_on", guard_obj=GD.Guard(CFG0))
    assert not r["ok"] and "pole A" in r["reason"] and r["completed"] == 0, r["reason"]
    assert cnt.writes == [] and cnt.moves == 0                       # only R[10] = 0 (halt): nothing to move
    assert [e for e in ev if e["kind"] == "collide_refused"]
    gl = os.path.join(r["folder"], "collide_guard.jsonl")
    recs = [json.loads(l) for l in open(gl)]
    assert recs[0]["ok"] is False and "check" in recs[0]["ms"] and recs[0]["ms"]["total"] < 1000
    r2, cnt2, ev2 = _run_pretend(POLE_PLAN, "pole_off", guard=False)
    assert r2["ok"] and cnt2.moves == 2, r2
    assert not [e for e in ev2 if e["kind"].startswith("collide_") and e["kind"] != "collide_static"]
    # and with the default settings (static check on in validation) the dry run itself already refuses it
    from realarm.core import dryrun
    d = dryrun(_plan_file(POLE_PLAN, "pole_dry"), CFG, out=lambda *a: None, skip_sim=True)
    assert not d["ok"] and "pole A" in d["reason"]


def test_guard_on_sends_exactly_what_guard_off_sends():
    r_on, c_on, ev_on = _run_pretend(CLEAR_PLAN, "clear_on", guard_obj=GD.Guard(CFG0))
    r_off, c_off, ev_off = _run_pretend(CLEAR_PLAN, "clear_off", guard=False)
    assert r_on["ok"] and r_off["ok"], (r_on["reason"], r_off["reason"])
    assert c_on.writes == c_off.writes and c_on.moves == c_off.moves == 3
    rb = lambda ev: [e["readback"] for e in ev if e["kind"] == "readback"]
    assert rb(ev_on) == rb(ev_off)
    kinds_off = [e["kind"] for e in ev_off]
    assert [k for k in [e["kind"] for e in ev_on] if not k.startswith("collide")] == kinds_off
    assert sum(e["kind"] == "collide_ok" for e in ev_on) == 3


def test_held_brick_through_a_tower_is_refused():
    def looker(after, cup, held):
        return World(obstacles=GD.static_obstacles(GD.load_cfg({})) + [TOWER])
    g = GD.Guard(CFG0, looker=looker)
    r, cnt, ev = _run_pretend(BRICK_PLAN, "tower", guard_obj=g)
    assert not r["ok"] and "tower (test)" in r["reason"], r["reason"]
    refused = [e for e in ev if e["kind"] == "collide_refused"]
    assert refused and "tower (test)" in refused[0]["reason"], refused
    rec = [json.loads(l) for l in open(os.path.join(r["folder"], "collide_guard.jsonl"))]
    bad = [x for x in rec if x.get("kind") == "move" and x.get("ok") is False][0]
    assert bad["label"].startswith("place: hover") and bad["held"] == [138.0, 74.0, 38.4], bad   # +5 mm a side
    assert any(h["part"].startswith("held") and "tower" in h["obstacle"] for h in bad["hits"]), bad["hits"]
    assert cnt.moves == 4                                  # first move, pick hover, descend (+ grip), rise; refused
    # the same plan with no tower runs to the end
    g2 = GD.Guard(CFG0, looker=lambda after, cup, held: World(obstacles=GD.static_obstacles(GD.load_cfg({}))))
    r2, cnt2, _ = _run_pretend(BRICK_PLAN, "notower", guard_obj=g2)
    assert r2["ok"], r2["reason"]


class _FakeWatch:
    """LiveWatch-like: trips (a hand) while the second move is under way."""

    def __init__(self, trip_on=2):
        self.n, self.trip_on, self.ev = 0, trip_on, None

    def arm(self, p_from, p_to, caps_along, world):
        self.n += 1
        assert caps_along(0.5)                              # the arm's capsules along the move are there

    def start(self):
        pass

    def stop(self):
        pass

    def poll(self):                                         # the guard polls after the move (no thread here)
        if self.n >= self.trip_on and self.ev is None:
            self.ev = Event("intruder", "A", "stop", "something new on the sheet outside the arm (a hand?)")
        return []

    def tripped(self):
        return self.ev


def test_live_watch_event_between_moves_ends_the_run():
    w = _FakeWatch(trip_on=2)
    r, cnt, ev = _run_pretend(CLEAR_PLAN, "watch", guard_obj=GD.Guard(CFG0, watch=w))
    assert not r["ok"] and "cameras saw something" in r["reason"] and "a hand" in r["reason"], r["reason"]
    assert cnt.moves == 2 and r["completed"] == 2              # the move under way finished; nothing after it
    assert [e for e in ev if e["kind"] == "collide_stop"]


class _FakeWrist:
    def __init__(self):
        self.calls = []

    def check_below(self, frame, expect):
        self.calls.append(expect)
        return {"ok": False, "reason": "something tall beside the brick", "score": 0.1}


class _FakeCams:
    readers = {"wrist": None}

    def fresh_frames(self, after=None, timeout=1.5):
        return {"wrist": np.zeros((1080, 1920, 3), np.uint8)}, {"wrist": {"fresh": True, "after_s": 0.01}}


def test_wrist_check_refuses_the_descend():
    fw = _FakeWrist()
    g = GD.Guard(CFG0, cams=_FakeCams(), looker=lambda after, cup, held: World(obstacles=list(GD.Guard(CFG0).static)),
                 wrist=fw)
    r, cnt, ev = _run_pretend(BRICK_PLAN, "wrist", guard_obj=g)
    assert not r["ok"] and "wrist camera" in r["reason"] and "descend" in r["reason"], r["reason"]
    assert cnt.moves == 2                                   # the first move and the pick hover; no descend
    assert fw.calls and fw.calls[0]["what"] == "brick" and fw.calls[0]["colour"] == "yellow" and not fw.calls[0]["held"]


def test_guard_never_raises_into_the_run_loop():
    def broken(after, cup, held):
        raise RuntimeError("camera thread died")
    g = GD.Guard(CFG0, looker=broken)
    why = g.before_move({"i": 0, "label": "x", "kind": "move"}, [-189.0, 474.0, Z + 200, -180, 0, 39.125],
                        [-150.0, 450.0, Z + 200, -180, 0, 39.125])
    assert why and "no usable look" in why                   # fail closed (no_cameras = refuse)
    g.c["no_cameras"] = "static"
    g.dirty = True
    assert g.before_move({"i": 0, "label": "x", "kind": "move"}, [-189.0, 474.0, Z + 200, -180, 0, 39.125],
                         [-150.0, 450.0, Z + 200, -180, 0, 39.125]) is None


class _StallsOn(_Counting):
    """The pretend link, but the n-th move never arrives (13:17: the operator let go during the place descend):
    TouchLink has already written R[14] / R[15]; move_linear then fails like the real 'did not answer'."""

    def __init__(self, robot, n):
        super().__init__(robot)
        self.n = n

    def move_linear(self, *a, **k):
        self.moves += 1
        if self.moves == self.n:
            from lab.robots import RobotError
            raise RobotError("TOUCH did not answer in time (is it running? step mode off?)")
        return self._r.move_linear(*a, **k)


def test_cup_still_on_after_the_13_17_stop():
    """Replays the 13:17 run (tests_collide/data/step7): R[14] = 1 went out with the pick descend (arrived), R[14] = 2
    with the place descend, which never arrived.  The valve was still ON, so the line must be printed, and only
    the line: nothing is sent after the stop."""
    from realarm.core import CUP_ON_TEXT, dryrun
    from realarm.pretend import PretendController
    from realarm.runlog import read as rd
    plan, live, sends = _step7()
    cfg = copy.deepcopy(CFG0)                          # the plan as it was run at 13:17 (no collision check then)
    pf = _plan_file(plan, "step7_cup")
    assert dryrun(pf, cfg, out=lambda *a: None, skip_sim=True)["ok"]
    stall = [k for k, e in enumerate(sends) if e["label"].startswith("place: descend")][0] + 1    # the 5th move
    said = []
    with PretendController(cfg) as pc:
        robot = _StallsOn(pc.link(), stall)
        r = _pretend_real(pf, pc=pc, robot=robot, cfg=cfg, guard=False, vacuum="none", out=said.append)
        n_writes = len(robot.writes)
    assert not r["ok"] and "did not answer" in r["reason"] and r["stopped_at"] == 6, r
    assert said.count(CUP_ON_TEXT) == 1, said
    ev = rd(os.path.join(r["folder"], "log.jsonl"))
    mine = [(e["label"], e["target"][:3]) for e in ev if e["kind"] == "send"]
    assert mine == [(e["label"], e["target"][:3]) for e in sends]             # the same moves as the 13:17 log
    cs = [e for e in ev if e["kind"] == "cup_still_on"][0]
    assert cs["last_arrived_R14"] == 1 and cs["last_written_R14"] == 2
    assert n_writes == len(robot.writes)                                       # nothing sent after the stop
    # a run that let go and arrived says nothing
    said.clear()
    with PretendController(cfg) as pc:
        r = _pretend_real(pf, pc=pc, robot=_StallsOn(pc.link(), 99), cfg=cfg, guard=False, vacuum="none",
                          out=said.append)
    assert r["ok"] and CUP_ON_TEXT not in said


def test_guard_defaults_on_and_static_only():
    assert GD.guard_wanted(CFG, None, "auto") is True
    assert GD.guard_wanted(CFG, None, "t1") is True                    # 5 Dec 13:45: ON in T1 too
    assert GD.guard_wanted(CFG, True, "t1") is True and GD.guard_wanted(CFG, False, "auto") is False
    for mode in ("auto", "t1"):                                        # default: static model, no cameras
        g = GD.make_guard(CFG, mode=mode, out=lambda *a: None)
        assert g.cams is None and g.watch is None and g.wrist is None
    st = copy.deepcopy(C.load_settings())
    st["collide"]["enabled"] = False
    assert GD.guard_wanted(C.load(settings=st), None, "t1") is False
