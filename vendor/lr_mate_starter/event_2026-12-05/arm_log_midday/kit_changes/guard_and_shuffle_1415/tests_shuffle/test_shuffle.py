"""tools/brick_shuffle.py: safe transfers, the step checks, state recovery, the T1 loop, capture, khaki and tower.

    python -m pytest -q tests_shuffle          (or: python tests_shuffle/test_shuffle.py)

Real runs go to the PRETEND controller only (realarm.core.real_run with a robot factory on 127.0.0.1, as
tests/test_realarm.py does); nothing here can reach the real arm.  Pictures: snap.py --fake, or the real pole-camera
pictures of 5 Dec in tests_shuffle/fixtures/arm (copied from the arm-log fixtures).
"""
from __future__ import annotations

import glob
import importlib.util
import json
import os
import re
import shutil
import sys
import tempfile
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import brick_shuffle as BS  # noqa: E402
from realarm import config as C  # noqa: E402

CFG = C.load()
TL = C.touch_limits(CFG)
FIX = os.path.join(HERE, "fixtures")
ARM = os.path.join(FIX, "arm")
NEAR = os.path.join(FIX, "near_miss_step7")
PARK4 = [BS.PARK_XY[0], BS.PARK_XY[1], BS.TRAVEL_HEIGHTS[0], 0.0]
REFUSALS = []             # realarm gate refusals on the pretend controller (for failure messages)


def _tmp():
    return tempfile.mkdtemp(prefix="test_shuffle_")


def _yellow(x=-166.4, y=436.9, a=-0.1, k=0, **kw):
    return {"kind": "yellow_2x4", "top_mm": 37.34, "x": x, "y": y, "angle": a, "k": k, "n": k, "level": 0,
            "other": None, **kw}


def _khaki(x=-300.0, y=360.0, a=0.0, other=None, level=0, k=0):
    return {"kind": "khaki_tall_2x4", "top_mm": 76.8, "x": x, "y": y, "angle": a, "k": k, "n": k, "level": level,
            "other": other}


def _write(d, name, plan):
    p = os.path.join(d, name)
    with open(p, "w") as f:
        json.dump(plan, f)
    return p


def _sequence_plans(st=None):
    """Plans for all 11 targets in order at every travel height, each picking where the last one put the brick."""
    st = dict(st or _yellow())
    out = []
    for k in range(len(BS.TARGETS)):
        st["k"] = k
        tgt = BS.next_target(st, False)
        out += [(tgt, BS.build_plan(st, tgt, f"t{k}", travel_h=H)) for H in BS.TRAVEL_HEIGHTS]
        st.update(x=tgt["x"], y=tgt["y"], angle=tgt["angle"])
    return out


# ------------------------------------------------------------------ 1. safe transfers
def test_all_targets_pass_the_wrist_turn_rule():
    for tgt, plan in _sequence_plans():
        moves = BS.plan_moves(plan, CFG, start=PARK4)
        assert BS.wrist_turn_problems(moves) == [], (tgt, BS.wrist_turn_problems(moves))
        H = plan["shuffle"]["travel_h"]
        for m in moves:                         # every turn happens up at the travel height
            if abs(BS.wrap180(m["a1"] - m["a0"])) > 0.5:
                assert min(m["h0"], m["h1"]) >= H - 0.5, (tgt, m)


def test_wrist_turn_rule_refuses_the_old_step_7_plan():
    with open(os.path.join(NEAR, "plan.json")) as f:
        old = json.load(f)
    probs = BS.wrist_turn_problems(BS.plan_moves(old, CFG, start=PARK4))
    assert probs and any("155 deg" in p for p in probs), probs
    hover = [m for m in BS.plan_moves(old, CFG, start=PARK4) if "place: hover" in m["label"]][0]
    assert BS.wrist_turn_problems([dict(hover, a1=hover["a0"] + 31.0)])
    assert not BS.wrist_turn_problems([dict(hover, a1=hover["a0"] + 29.0)])


def test_old_step_7_plan_is_refused_by_the_guard():
    d = _tmp()
    shutil.copy(os.path.join(NEAR, "plan.json"), os.path.join(d, "old7.json"))
    probs = BS.guard_check(os.path.join(d, "old7.json"), CFG, _yellow(-200, 350, 75))
    assert probs and any("handrail" in p or "wrist turns" in p for p in probs), probs


def test_placeholder_rail_footprint_rule_follows_the_shapes():
    R = 107.0                                   # the brief's tool reach, to test the shapes
    bar = [{"placeholder": True, "p0": [-560.0, 640.0], "p1": [210.0, 640.0], "dia": 40.0, "label": "bar"}]
    y_ok = 640.0 - 20.0 - R - BS.RAIL_MARGIN - 1.0
    assert not BS.rail_problems(-190, y_ok, "t", bar, R) and BS.rail_problems(-190, y_ok + 2.0, "t", bar, R)
    box = [{"placeholder": True, "box": {"x": [-560.0, 210.0], "y": [610.0, 700.0], "h": [-5.0, 500.0]}}]
    y_ok = 610.0 - R - BS.RAIL_MARGIN - 1.0
    assert not BS.rail_problems(-190, y_ok, "t", box, R) and BS.rail_problems(-190, y_ok + 2.0, "t", box, R)
    assert BS.rail_problems(-190, 650, "t", box, R)                                      # inside it
    tube = [{"placeholder": True, "axis": [[-304.0, 711.2, 342.4], [-44.0, 713.2, 347.7]], "x_range": [-560, 210],
             "dia": 31.1}]
    assert BS.rail_problems(-190, 540, "t", tube, R) and not BS.rail_problems(-190, 470, "t", tube, R)
    post = [{"placeholder": True, "uprights": [{"x": -400.0, "y": 300.0, "size": [40.0, 40.0], "h": [0, 300]}]}]
    assert BS.rail_problems(-300, 300, "t", post, R) and not BS.rail_problems(-100, 300, "t", post, R)
    assert not BS.rail_problems(-190, 650, "t", [dict(box[0], placeholder=False)], R)    # measured: check_plan's
    assert BS.rails() and BS.tool_reach() >= 210.0                                          # collide/config.json


def test_plan_shape_turns_only_at_the_travel_height_and_parks():
    for tgt, plan in _sequence_plans()[18:21]:
        s = plan["steps"]
        H = plan["shuffle"]["travel_h"]
        assert [x["op"] for x in s] == ["move", "move", "pick", "move", "move", "place", "move", "move"]
        h = [round(x["xyz_mm"][2] - TL["pr21_z"], 1) for x in s]
        assert h[0] == h[1] == h[3] == h[4] == h[6] == h[7] == H
        assert s[1]["yaw_deg"] == s[2]["yaw_deg"] == s[3]["yaw_deg"] and s[4]["yaw_deg"] == s[5]["yaw_deg"] == s[6]["yaw_deg"]
        assert s[-1]["xyz_mm"][:2] == list(BS.PARK_XY) and s[-1]["yaw_deg"] == 0.0


def test_lowest_travel_height_that_check_plan_passes_is_used():
    d = _tmp()
    st = _yellow(-300, 360, 0)
    tgt = {"x": -120.0, "y": 360.0, "angle": -60.0, "level": 0, "stack": False, "k": 3}
    seen = []
    real = BS.guard_check

    def fake(path, cfg, s_, start=None):
        H = json.load(open(path))["shuffle"]["travel_h"]
        seen.append(H)
        return [] if H >= 350.0 else ["the wrist camera would pass only 5 mm over the handrail"]
    BS.guard_check = fake
    try:
        plan, refused = BS.choose_height(st, tgt, "t", os.path.join(d, "p.json"), CFG)
        assert plan["shuffle"]["travel_h"] == 350.0 and list(refused or plan["shuffle"]["heights_refused"]) == ["300"]
        assert json.load(open(os.path.join(d, "p.json")))["shuffle"]["travel_h"] == 350.0
        BS.guard_check = lambda *a, **k: ["no"]
        plan, refused = BS.choose_height(st, tgt, "t", os.path.join(d, "p.json"), CFG)
        assert plan is None and list(refused) == ["300", "350", "400"]
    finally:
        BS.guard_check = real
    assert seen == [300.0, 350.0]


def test_refused_step_is_skipped_recorded_and_never_run():
    d = _tmp()
    BS.save_state(d, _yellow(-200, 350, 75, k=7))
    old = BS.TARGETS[7]
    BS.TARGETS[7] = (-100.0, 705.0, 0.0)          # right under the measured handrail: no height makes it safe
    calls = []
    ctx = BS.Ctx(d=d, pics=d, stop_file=os.path.join(d, "STOP"), cfg=CFG, out=lambda *a: None,
                 dryrun=lambda p: calls.append(("dry", p)) or (True, ""),
                 real=lambda p, n: calls.append(("real", p)) or (0, None, False), snap=lambda s: 0)
    try:
        r = BS.one_step(ctx, "yellow_2x4")
    finally:
        BS.TARGETS[7] = old
    assert r["result"] == "skipped" and calls == [], (r, calls)
    st = BS.load_state(d, "yellow_2x4")
    assert st["k"] == 8 and (st["x"], st["y"], st["angle"]) == (-200, 350, 75)
    rec = [json.loads(x) for x in open(os.path.join(d, "records.jsonl"))][-1]
    assert rec["skipped"] and rec["k"] == 7 and sorted(rec["heights_refused"]) == ["300", "350", "400"], rec
    assert any("handrail" in x for x in rec["reason"]), rec["reason"]


# ------------------------------------------------------------------ the pretend controller
class _Flange:
    """The real controller reports the flange (Z + real_z_offset); TouchLink(real=True) takes it off again."""

    def __init__(self, robot, dz):
        self._r, self._dz = robot, dz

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

    def __getattr__(self, name):
        return getattr(self._r, name)


def _pretend_ctx(pc, d, stop_file=None, real_calls=None, after_snap=None):
    from realarm.core import dryrun, real_run
    from realarm.gates import GateRefused
    dz = TL.get("real_z_offset", 0.0)
    snap = _snap_module()

    def dry(p):
        r = dryrun(p, CFG, out=lambda *a: None, skip_sim=True)
        return r["ok"], r["reason"]

    def real(p, name):
        if real_calls is not None:
            real_calls.append(p)
        for _ in range(60):                     # other test runs on this computer share realarm's MOTION.lock
            try:
                r = real_run(p, "pretend", cfg=CFG, out=lambda *a: None, read=lambda s: "run on robot", env={},
                             isatty=lambda: True, robot_factory=lambda: _Flange(pc.link(), dz), vacuum="none",
                             guard=False)
            except GateRefused as e:
                REFUSALS.append(f"{e.gate}: {e.text}")
                if e.gate == "lock":
                    time.sleep(1.0)
                    continue
                return 3, None, False
            return (0 if r.get("ok") else 2), r.get("folder"), False
        return 3, None, False

    def snp(shot):
        rc = snap.main([shot, BS.CAMS, "--fake", "--out", d])
        if after_snap:
            after_snap(shot)
        return rc
    return BS.Ctx(d=d, pics=d, stop_file=stop_file or os.path.join(d, "STOP"), cfg=CFG, out=lambda *a: None,
                  dryrun=dry, real=real, snap=snp)


def _snap_module():
    spec = importlib.util.spec_from_file_location("i21snap", os.path.join(ROOT, "issue21", "snap.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _readbacks(folder):
    evs = [json.loads(x) for x in open(os.path.join(folder, "log.jsonl"))]
    return [e for e in evs if e["kind"] == "readback"]


def test_steps_on_the_pretend_controller_turn_only_high_and_record_truth():
    from realarm.pretend import PretendController
    d = _tmp()
    BS.save_state(d, _yellow())
    folders = []
    with PretendController(CFG) as pc:
        ctx = _pretend_ctx(pc, d)
        real = ctx.real
        ctx.real = lambda p, n: (lambda r: folders.append(r[1]) or r)(real(p, n))
        assert BS.loop(ctx, 3, "yellow_2x4") == 0, REFUSALS[-1:]
    recs = [json.loads(x) for x in open(os.path.join(d, "records.jsonl"))]
    done = [r for r in recs if r.get("shot")]
    st = BS.load_state(d, "yellow_2x4")
    last = done[-1]["to"]
    assert (st["x"], st["y"], st["angle"], st["n"]) == (last["x"], last["y"], last["angle"], 3), st
    assert st["k"] == len([r for r in recs if r.get("k") is not None]) and st["park_h"] == done[-1]["travel_h"]
    assert all(r["travel_h"] in BS.TRAVEL_HEIGHTS for r in done)
    for f in folders:                            # what the arm really did: never a big turn low down
        rb = _readbacks(f)
        prev = list(PARK4)
        for e in rb:
            h = e["R13"]
            a = e["R15"]
            if abs(BS.wrap180(a - prev[3])) > BS.TURN_LOW_MAX_DEG:
                assert min(h, prev[2]) >= BS.TURN_LOW_H, (f, e)
            prev = [0, 0, h, a]
    assert [r["shot"] for r in done] == ["shuffle_00", "shuffle_01", "shuffle_02"]
    pos = json.load(open(os.path.join(d, "shuffle_02_positions.json")))
    b = pos["bricks"][-1]
    assert (b["x"], b["y"], b["angle"], b["level"]) == (last["x"], last["y"], last["angle"], 0)
    assert b["picked_from"]["x"] == done[1]["to"]["x"] and f"{done[-1]['travel_h']:.0f} mm" in pos["arm"]
    assert len(pos["camera_log"]) == 2 and os.path.exists(os.path.join(d, "shuffle_02_cam_a.jpg"))


def test_stop_file_stops_the_loop_between_steps():
    from realarm.pretend import PretendController
    d = _tmp()
    stop = os.path.join(d, "STOP")
    BS.save_state(d, _yellow())
    calls = []
    with PretendController(CFG) as pc:
        ctx = _pretend_ctx(pc, d, stop_file=stop, real_calls=calls,
                           after_snap=lambda s: open(stop, "w").close())
        assert BS.loop(ctx, 5, "yellow_2x4") == 1
    assert len(calls) == 1
    info = json.load(open(os.path.join(d, "STOPPED.json")))
    assert info["clean"] and "STOP file" in info["reason"]
    assert "cup holding: no" in open(os.path.join(d, "STOPPED.txt")).read()
    assert BS.stopped_block(BS.Ctx(d=d, stop_file=stop, cfg=CFG)) is None      # a clean stop does not block


def test_cup_state_from_the_13_17_near_miss_log():
    with open(os.path.join(NEAR, "plan.json")) as f:
        plan = json.load(f)
    c = BS.cup_state(NEAR, plan, CFG)
    assert c["holding"] is True and c["valve_r14"] == 1 and c["last_written_r14"] == 2, c


def test_failed_real_run_stops_without_retry_and_blocks_until_cleared():
    d = _tmp()
    BS.save_state(d, _yellow())
    calls = []
    ctx = BS.Ctx(d=d, pics=d, stop_file=os.path.join(d, "STOP"), cfg=CFG, out=lambda *a: None,
                 dryrun=lambda p: (True, "dry run PASSED"),
                 real=lambda p, n: calls.append(p) or (2, NEAR, False), snap=lambda s: 0)
    assert BS.loop(ctx, 4, "yellow_2x4") == 1
    assert len(calls) == 1
    txt = open(os.path.join(d, "STOPPED.txt")).read()
    assert "YES, the cup is still holding" in txt and "last R[14] written: 2" in txt and "CUP_OFF.bat" in txt, txt
    st = BS.load_state(d, "yellow_2x4")
    assert (st["x"], st["y"], st["k"], st["n"]) == (-166.4, 436.9, 0, 0)
    assert BS.loop(ctx, 1, "yellow_2x4") == 2 and len(calls) == 1             # refuses to start again
    assert BS.main(["--at", "-300", "360", "0"], ctx=ctx) == 0                 # a person sets the pose: cleared
    assert not os.path.exists(os.path.join(d, "STOPPED.txt"))
    assert BS.load_state(d, "yellow_2x4")["x"] == -300


def test_gate_refusal_is_a_clean_stop():
    d = _tmp()
    BS.save_state(d, _yellow())
    ctx = BS.Ctx(d=d, pics=d, stop_file=os.path.join(d, "STOP"), cfg=CFG, out=lambda *a: None,
                 dryrun=lambda p: (True, ""), real=lambda p, n: (3, None, False), snap=lambda s: 0)
    assert BS.loop(ctx, 2, "yellow_2x4") == 1
    assert json.load(open(os.path.join(d, "STOPPED.json")))["clean"] is True


# ------------------------------------------------------------------ 2. state recovery
def test_at_sets_the_pose_and_refuses_outside_the_box():
    d = _tmp()
    ctx = BS.Ctx(d=d, pics=d, stop_file=os.path.join(d, "STOP"), cfg=CFG, out=lambda *a: None)
    assert BS.main(["--brick", "khaki_tall_2x4", "--at", "-250", "400", "30"], ctx=ctx) == 0
    st = BS.load_state(d, "khaki_tall_2x4")
    assert (st["x"], st["y"], st["angle"], st["top_mm"], st["level"]) == (-250, 400, 30, 76.8, 0)
    for bad in (["--at", "300", "400", "0"], ["--at", "-250", "400", "95"]):
        try:
            BS.main(bad, ctx=ctx)
        except SystemExit:
            continue
        raise AssertionError(f"{bad} was accepted")


def test_other_at_sets_only_the_other_brick():
    d = _tmp()
    ctx = BS.Ctx(d=d, pics=d, stop_file=os.path.join(d, "STOP"), cfg=CFG, out=lambda *a: None)
    assert BS.main(["--brick", "khaki_tall_2x4", "--other-at", "-300", "360", "0"], ctx=ctx) == 0
    st = BS.load_state(d, "khaki_tall_2x4")
    assert st["x"] is None and st["other"]["x"] == -300
    assert BS.one_step(ctx, "khaki_tall_2x4")["result"] == "nothing"         # no pose for the moving brick yet
    assert BS.main(["--brick", "khaki_tall_2x4", "--at", "-120", "360", "-60"], ctx=ctx) == 0
    st = BS.load_state(d, "khaki_tall_2x4")
    assert (st["x"], st["other"]["x"]) == (-120, -300)


def test_ctrl_c_during_a_real_run_writes_stopped_and_closes_the_recording():
    d = _tmp()
    BS.save_state(d, _yellow())
    closed = []

    class Rec:
        folder = None

        def start(self):
            return True

        def stop(self):
            closed.append(True)
            return {}
    ctx = BS.Ctx(d=d, pics=d, stop_file=os.path.join(d, "STOP"), cfg=CFG, out=lambda *a: None,
                 dryrun=lambda p: (True, ""), real=lambda p, n: (2, NEAR, True), snap=lambda s: 0, capture=Rec())
    assert BS.loop(ctx, 3, "yellow_2x4") == 130 and closed == [True]
    info = json.load(open(os.path.join(d, "STOPPED.json")))
    assert not info["clean"] and "Ctrl+C" in info["reason"] and info["cup"]["holding"] is True


def _arm(shot):
    return os.path.join(ARM, shot, "cam_a.jpg"), os.path.join(ARM, shot, "cam_b.jpg")


def test_look_on_shuffle_00_is_within_15_mm_of_the_commanded_pose():
    pos = json.load(open(os.path.join(ARM, "shuffle_00", "positions.json")))["bricks"][0]
    r = BS.look("yellow_2x4", _arm("shuffle_00"), out=lambda *a: None)
    assert r["ok"], r
    err = ((r["x"] - pos["x"]) ** 2 + (r["y"] - pos["y"]) ** 2) ** 0.5
    assert err < 15.0 and abs(BS.wrap_half(r["angle"] - pos["angle"])) < 6.0, (r, err)


def test_look_reproduces_the_commanded_flange_within_3_mm():
    """CUPFIT's bias and cup offset: the flange that grips the brick centre.  At a wrist angle 180 deg from the one
    it was put down with (shuffle_01: 90 deg is at TOUCH2's limit, the look picks -89.x), the cup offset turns with
    R, so the right flange differs; there the brick centre it implies must match instead."""
    assert abs(BS.BRICK_YAW_AT_WRIST0 - (139.1 - 180.0)) < 0.05
    rr = float(TL["pr21_wpr"][2])
    for f in sorted(glob.glob(os.path.join(ARM, "shuffle_0*"))):
        pos = json.load(open(os.path.join(f, "positions.json")))["bricks"][0]
        r = BS.look("yellow_2x4", _arm(os.path.basename(f)), out=lambda *a: None)
        assert r["ok"], (f, r)
        turn = BS.wrap180(r["angle"] - pos["angle"])
        if abs(turn) < 6.0:
            err = ((r["x"] - pos["x"]) ** 2 + (r["y"] - pos["y"]) ** 2) ** 0.5
        else:
            assert abs(abs(turn) - 180.0) < 6.0, (f, r["angle"], pos["angle"])
            cx, cy = BS.rot(rr + pos["angle"], BS.CUP_OFFSET)
            lx, ly = BS.rot(rr + r["angle"], BS.CUP_OFFSET)
            err = ((r["x"] + lx - pos["x"] - cx) ** 2 + (r["y"] + ly - pos["y"] - cy) ** 2) ** 0.5
        assert err < 3.0, (os.path.basename(f), r["x"], r["y"], r["angle"], pos["x"], pos["y"], pos["angle"], err)


def test_look_refuses_and_leaves_the_state_alone():
    d = _tmp()
    BS.save_state(d, _yellow())
    ctx = BS.Ctx(d=d, pics=d, stop_file=os.path.join(d, "STOP"), cfg=CFG, out=lambda *a: None)
    assert BS.main(["--look", "--images", *_arm("empty")], ctx=ctx) == 1                   # not found
    a, _ = _arm("shuffle_00")
    _, b = _arm("shuffle_03")
    assert BS.main(["--look", "--images", a, b], ctx=ctx) == 1                             # cameras disagree
    old = BS.LOOK_MAX_DISAGREE
    BS.LOOK_MAX_DISAGREE = 1.0
    try:
        r = BS.look("yellow_2x4", _arm("shuffle_00"), out=lambda *a: None)
        assert not r["ok"] and "disagree" in r["reason"], r
    finally:
        BS.LOOK_MAX_DISAGREE = old
    assert BS.load_state(d, "yellow_2x4")["x"] == -166.4
    assert BS.main(["--look", "--images", *_arm("shuffle_00")], ctx=ctx) == 0
    assert abs(BS.load_state(d, "yellow_2x4")["x"] + 300) < 15


# ------------------------------------------------------------------ 3. capture
def _fake_capture(d, pc):
    root = os.path.join(d, "capture")
    return BS.Capture(d, label="shuffle_t1", cmd=[sys.executable, os.path.join(HERE, "fake_capture.py"),
                                                  "shuffle_t1", "wrist"],
                      env={"CAPTURE_ROOT": root, "CAPTURE_RUNS": d}, robot_host=pc.host, out=lambda *a: None)


def _closed(cap_folder, root):
    m = json.load(open(os.path.join(cap_folder, "manifest.json")))
    assert m["complete"] is True, m
    assert set(m["cameras"]) == {"wrist"}, m["cameras"]
    rob = [json.loads(x) for x in open(os.path.join(cap_folder, "robot.jsonl"))]
    assert any(r.get("ok") and r.get("pose") for r in rob), rob[:3]
    assert not glob.glob(os.path.join(root, "ACTIVE_*.json"))


def test_capture_settings_keep_the_pole_cameras_free():
    d = _tmp()
    cap = BS.Capture(d, out=lambda *a: None, env={"CAPTURE_ROOT": os.path.join(d, "c")})
    assert cap.command()[-2:] == ["--roles", "wrist"]
    s = json.load(open(cap._settings()))
    assert s["record"]["roles"] == ["wrist"] and s["robot"]["hz"] == 4.0


def test_capture_closes_cleanly_after_a_stop_file_and_after_a_failed_step():
    from realarm.pretend import PretendController
    d = _tmp()
    stop = os.path.join(d, "STOP")
    BS.save_state(d, _yellow())
    with PretendController(CFG) as pc:
        ctx = _pretend_ctx(pc, d, stop_file=stop, after_snap=lambda s: open(stop, "w").close())
        ctx.capture = _fake_capture(d, pc)
        assert BS.loop(ctx, 3, "yellow_2x4") == 1
        _closed(ctx.capture.folder, os.path.join(d, "capture"))
        os.remove(stop)
        BS.clear_stopped(ctx)
        ctx.real = lambda p, n: (2, NEAR, False)
        ctx.capture = _fake_capture(d, pc)
        assert BS.loop(ctx, 3, "yellow_2x4") == 1
        _closed(ctx.capture.folder, os.path.join(d, "capture"))
        assert not json.load(open(os.path.join(d, "STOPPED.json")))["clean"]


# ------------------------------------------------------------------ 4. khaki and the tower
def test_khaki_and_tower_plans_heights_and_press():
    other = {"kind": "khaki_tall_2x4", "top_mm": 76.8, "x": -300.0, "y": 360.0, "angle": 0.0}
    st = _khaki(-120.0, 360.0, -60.0, other=other)
    tgt = BS.next_target(st, True)
    assert tgt["stack"] and (tgt["x"], tgt["y"], tgt["angle"], tgt["level"]) == (-300.0, 360.0, 0.0, 1)
    plan = BS.build_plan(st, tgt, "tower")
    sh = plan["shuffle"]
    assert abs(sh["place_h"] - (76.8 + 76.8 - BS.GRIP_PRESS + 1.0 - BS.STACK_PRESS)) < 1e-6 and sh["press_mm"] == 3.0
    assert BS.height_problems(st, tgt, plan) == []
    for x in plan["steps"]:
        assert 0.0 <= x["xyz_mm"][2] - TL["pr21_z"] <= 500.0
    assert BS.wrist_turn_problems(BS.plan_moves(plan, CFG, start=PARK4)) == []
    d = _tmp()
    ok, refused = BS.choose_height(st, tgt, "tower", os.path.join(d, "tower.json"), CFG)
    assert ok is not None, refused
    up = dict(st, x=-300.0, y=360.0, angle=0.0, level=1)                  # on top: next is back to the sheet
    t2 = BS.next_target(up, True)
    assert not t2["stack"] and t2["level"] == 0
    p2 = BS.build_plan(up, t2, "unstack")
    assert abs(p2["shuffle"]["grip_h"] - (153.6 - BS.GRIP_PRESS)) < 1e-6
    assert BS.gap_problems(dict(st, other=dict(other, x=-180.0, y=360.0)), BS.next_target(dict(st, k=3), False))


def test_tower_on_the_pretend_controller_records_both_levels():
    from realarm.pretend import PretendController
    d = _tmp()
    other = {"kind": "khaki_tall_2x4", "top_mm": 76.8, "x": -300.0, "y": 360.0, "angle": 0.0, "from": "test"}
    BS.save_state(d, _khaki(-120.0, 360.0, -60.0, other=other, k=0))
    with PretendController(CFG) as pc:
        ctx = _pretend_ctx(pc, d)
        assert BS.loop(ctx, 2, "khaki_tall_2x4", stack_on=True) == 0, REFUSALS[-1:]
    recs = [json.loads(x) for x in open(os.path.join(d, "records.jsonl")) if '"shot"' in x]
    assert [r["shot"] for r in recs] == ["tower_2_00", "khaki_2_01"], [r["shot"] for r in recs]
    pos = json.load(open(os.path.join(d, "tower_2_00_positions.json")))
    lv = sorted((b["level"], b["top_mm"]) for b in pos["bricks"])
    assert lv == [(0, 76.8), (1, 153.6)], lv


# ------------------------------------------------------------------ launchers
def test_launchers_crlf_and_start_in_the_kit():
    for name in ("SHUFFLE_T1.bat", "SHUFFLE_ONE.bat", "SHUFFLE_LOOK.bat", "SHUFFLE_STATUS.bat"):
        p = os.path.join(ROOT, "scripts", name)
        data = open(p, "rb").read()
        data.decode("ascii")
        assert data.count(b"\n") == data.count(b"\r\n"), name
        cmds = [x for x in data.decode().split("\r\n") if x.strip() and not x.lower().startswith(("@echo", "rem"))]
        assert cmds[0] == 'cd /d "%~dp0.."', (name, cmds[0])
        assert b"tools\\brick_shuffle.py" in data


def main():
    tests = [(k, v) for k, v in globals().items() if k.startswith("test_") and callable(v)]
    ok, t0 = 0, time.time()
    for name, f in tests:
        t = time.time()
        try:
            f()
            print(f"PASS {name} ({time.time() - t:.1f} s)", flush=True)
            ok += 1
        except Exception:
            print(f"FAIL {name}", flush=True)
            traceback.print_exc()
    print(f"{ok}/{len(tests)} passed ({time.time() - t0:.0f} s)")
    return 0 if ok == len(tests) else 1


if __name__ == "__main__":
    sys.exit(main())
