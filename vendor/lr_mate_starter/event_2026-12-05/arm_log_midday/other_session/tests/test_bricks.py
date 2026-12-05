"""Bricks (5 Dec): find toy bricks with the pole cameras, plan pick -> rotate -> place / stack / build, dry run.
SYNTHETIC images and the PRETEND controller only (no camera, no robot).

    PYTHONPATH=. python tests/test_bricks.py          (PASS/FAIL per test and "N/M passed"; a few minutes)
"""
from __future__ import annotations

import glob
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
TMP = tempfile.mkdtemp(prefix="bricks_test_")
os.environ["REALCAM_DIR"] = os.path.join(TMP, "cfg")
os.environ["REALCAM_RUNS"] = os.path.join(TMP, "runs")
os.makedirs(os.environ["REALCAM_DIR"], exist_ok=True)

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from realcam.calib import Sheet2Robot  # noqa: E402
from realcam.find import bricks_cfg, find_bricks, wrap_yaw  # noqa: E402
from realcam.geometry import box_corners, c920_estimate, cube_corners, pose_Rt  # noqa: E402
from realcam.sheet import detect_markers, locate_camera  # noqa: E402
from realcam.synth import pole_camera, render  # noqa: E402
from realarm import brickplan as BP  # noqa: E402
from realarm import config as C  # noqa: E402

# the real 5 Dec sheet -> robot fit (legacy_photo layout: the A3 sheet beside the robot, inside TOUCH2's box)
REAL_S2R = json.load(open(os.path.join(ROOT, "realcam", "sheet2robot.json")))
S2R = Sheet2Robot(REAL_S2R)
KINDS = bricks_cfg()
K = np.array(c920_estimate()["K"])
QUIET = dict(out=lambda *a, **k: None)


def dims(kind):
    k = KINDS["kinds"][kind]
    return [k["L"], k["W"], k["H"]]


def scene_images(scene, side_shade=1.0, seed=0):
    frames, models = {}, {}
    for i, cam in enumerate("AB"):
        R, t = pole_camera(cam)
        img = render(R, t, scene, seed=seed + i, side_shade=side_shade)
        Rp, tp = pose_Rt(locate_camera(detect_markers(img), K, np.zeros(5)))
        frames[cam] = img
        models[cam] = {"K": K, "dist": np.zeros(5), "R": Rp, "t": tp}
    return frames, models


def brick(kind, sx, sy, syaw, colour="tan"):
    return {"kind": colour, "x": sx, "y": sy, "yaw": syaw, "dims": dims(kind), "k": kind}


def check_found(res, scene, tol_mm=3.0, tol_deg=3.0):
    worst = [0.0, 0.0]
    for c in scene:
        if c["kind"] == "mat":
            continue
        got = sorted(res["bricks"], key=lambda b: math.hypot(b["sheet_x"] - c["x"], b["sheet_y"] - c["y"]))[0]
        e = math.hypot(got["sheet_x"] - c["x"], got["sheet_y"] - c["y"])
        ye = abs(wrap_yaw(got["sheet_yaw"] - c["yaw"], KINDS["kinds"][c["k"]]["sym_deg"]))
        assert got["kind"] == c["k"], (c, got["kind"], got["kind_scores"])
        assert e < tol_mm and ye < tol_deg, (c, got, e, ye)
        X, Y = S2R.to_robot(c["x"], c["y"])
        er = math.hypot(got["x"] - X, got["y"] - Y)
        yr = abs(wrap_yaw(got["yaw"] - S2R.yaw_to_robot(c["yaw"]), KINDS["kinds"][c["k"]]["sym_deg"]))
        assert er < tol_mm and yr < tol_deg, (got, X, Y, er, yr)
        assert abs(got["height"] - (S2R.plate_z + KINDS["kinds"][c["k"]]["H"] - S2R.pr21_z)) < 0.01, got
        worst = [max(worst[0], e), max(worst[1], ye)]
    return worst


def fake_find(rows):
    """A bricks find result as `bricks find` writes it, for bricks at sheet poses (robot numbers via the real fit)."""
    out = []
    for i, (bid, kind, sx, sy, syaw) in enumerate(rows):
        k = KINDS["kinds"][kind]
        X, Y = S2R.to_robot(sx, sy)
        out.append({"id": bid, "kind": kind, "colour": bid.split("_")[0], "L": k["L"], "W": k["W"], "H": k["H"],
                    "sym_deg": k["sym_deg"], "sheet_x": sx, "sheet_y": sy, "sheet_yaw": syaw, "x": X, "y": Y,
                    "yaw": wrap_yaw(S2R.yaw_to_robot(syaw), k["sym_deg"]), "plate_z": S2R.plate_z,
                    "top_z": S2R.plate_z + k["H"], "height": S2R.plate_z + k["H"] - S2R.pr21_z,
                    "confidence": 0.95, "n_cams": 2, "flags": []})
    return {"bricks": out}


def world(rows, **kw):
    return BP.World.from_find(fake_find(rows), C.load(), s2r=S2R, **kw)


def dry(plan, name):
    from realarm.core import dryrun
    p = os.path.join(TMP, f"{name}.json")
    json.dump(plan, open(p, "w"), indent=1)
    r = dryrun(p, **QUIET)
    assert r["ok"], (name, r["reason"], r["problems"][:3])
    assert r["sim_ok"] is True, (name, r)
    return r


def steps_of(plan, op):
    return [s for s in plan["steps"] if s["op"] == op]


# ------------------------------------------------------------------ geometry and finding
def test_box_corners_match_cube_corners():
    assert np.allclose(box_corners(12.0, 34.0, 27.0, 60.0, 60.0, 60.0), cube_corners(12.0, 34.0, 27.0, 60.0))
    P = box_corners(0.0, 0.0, 90.0, 128.0, 64.0, 38.4)
    assert np.allclose(sorted(np.abs(P[:4, 0])), [32] * 4) and np.allclose(P[:4, 2], -38.4)


def test_find_tan_bricks_d2_d7_at_various_yaws():
    worst = [0.0, 0.0]
    t0 = time.time()
    scenes = [[brick("D2", 110, 90, 10), brick("D7", 300, 200, 75)],
              [brick("D2", 300, 100, -35), brick("D7", 120, 210, 120)],
              [brick("D2", 210, 150, 0), brick("D2", 345, 80, 90), brick("D7_end", 80, 225, 30)],
              [brick("D7", 200, 90, 160), brick("D2", 310, 215, 47)]]
    for n, sc in enumerate(scenes):
        frames, models = scene_images(sc, seed=3 * n)
        res = find_bricks(frames, models, KINDS, S2R)
        assert len(res["bricks"]) == len(sc), [b["kind"] for b in res["bricks"]]
        w = check_found(res, sc)
        worst = [max(worst[0], w[0]), max(worst[1], w[1])]
        assert all(b["n_cams"] == 2 and b["in_touch_box"] for b in res["bricks"]), res["bricks"]
    print(f"      bricks: worst {worst[0]:.2f} mm, {worst[1]:.2f} deg ({time.time() - t0:.0f} s for {len(scenes)} scenes)")


def test_find_bricks_with_lit_sides():
    sc = [brick("D2", 120, 100, -60), brick("D7", 300, 210, 20), brick("D7_end", 320, 70, 100)]
    frames, models = scene_images(sc, side_shade=1.4, seed=7)          # some sides pass the colour test, some not
    res = find_bricks(frames, models, KINDS, S2R)
    assert len(res["bricks"]) == 3
    check_found(res, sc)


def test_white_bricks_off_by_default_and_found_on_a_dark_mat():
    mat = {"kind": "mat", "x": 210, "y": 150, "yaw": 0, "dims": [210, 140, 1.0]}
    sc = [mat, brick("D2", 210, 150, 15, colour="white")]
    frames, models = scene_images(sc, seed=11)
    res = find_bricks(frames, models, KINDS, S2R)
    assert res["bricks"] == [] and any("dark mat" in w for w in res["warnings"]), res
    res = find_bricks(frames, models, KINDS, S2R, colours_on=["tan", "white"], kinds=["D2"])
    assert len(res["bricks"]) == 1 and res["bricks"][0]["colour"] == "white", res["bricks"]
    check_found(res, sc)


# ------------------------------------------------------------------ planning rules
def test_wrist_choice_and_equivalent_turns():
    assert BP.choose_wrist(90, 180) == (0.0, 90.0, 90.0)
    assert BP.choose_wrist(135, 180) == (0.0, -45.0, -45.0)          # same pose as +135 for a 2x4, smaller turn
    assert BP.choose_wrist(-100, 90) == (0.0, -10.0, -10.0)          # square: every 90 deg
    assert BP.choose_wrist(170, 360) == (-80.0, 90.0, 170.0)         # front/back matters: split over the wrist
    try:
        BP.choose_wrist(120, 360, lim=45)
        raise AssertionError("must refuse")
    except BP.BrickPlanError as e:
        assert "wrist limit" in str(e)


def test_stud_grid_checks():
    k = KINDS["kinds"]
    lo = BP.Brick("lo", "D2", "tan", 0, 0, 30, 0, k["D2"])
    up = lambda kind, off, yaw: BP.Brick("up", kind, "tan", *BP._rot(30, (off, 0)), 30 + yaw, 38.4, k[kind])
    assert BP.stud_check(up("D2", 0, 0), lo)["engaged"] == 4 and BP.stud_check(up("D2", 0, 180), lo)["ok"]
    assert not BP.stud_check(up("D2", 16, 0), lo)["ok"] and BP.stud_check(up("D2", 32, 0), lo)["ok"]
    assert not BP.stud_check(up("D2", 0, 5), lo)["ok"]                       # off the grid
    assert not BP.stud_check(up("D1", 0, 0), lo)["ok"] and BP.stud_check(up("D1", 16, 0), lo)["ok"]
    assert BP.stud_check(up("D2", 32, 90), lo)["ok"] and not BP.stud_check(up("D2", 48, 90), lo)["ok"]
    cap = BP.Brick("cap", "D4", "tan", 0, 0, 0, 0, k["D4"])
    assert "no studs" in " ".join(BP.stud_check(BP.Brick("u", "D2", "tan", 0, 0, 0, 38.4, k["D2"]), cap)["problems"])
    end = BP.Brick("e", "D7_end", "tan", 0, 0, 0, 0, k["D7_end"])
    assert not BP.stud_check(BP.Brick("u", "D2", "tan", 0, 0, 0, 128, k["D2"]), end)["ok"]


def test_plain_touch_is_refused():
    w = BP.World.from_find(fake_find([("tan_D2_1", "D2", 210, 150, 0)]), C.load(touch_v2=False), s2r=S2R)
    try:
        BP.plan_rotate(w, "tan_D2_1", 45)
        raise AssertionError("plain TOUCH ignores the wrist angle: must refuse")
    except BP.BrickPlanError as e:
        assert "TOUCH2" in str(e), e


ROWS = [("tan_D2_1", "D2", 110, 90, 10), ("tan_D2_2", "D2", 330, 230, 70), ("tan_D2_3", "D2", 340, 70, -20),
        ("tan_D7_1", "D7", 110, 232, 0)]


def test_rotate_plan_and_dry_run():
    w = world(ROWS)
    b = w.get("tan_D2_1")
    x0, y0, yaw0 = b.x, b.y, b.yaw
    plan = BP.plan_rotate(w, "tan_D2_1", 90)
    pk, pl = steps_of(plan, "pick")[0], steps_of(plan, "place")[0]
    assert pk["xyz_mm"][:2] == pl["xyz_mm"][:2] == [round(x0, 1), round(y0, 1)]
    assert pk["yaw_deg"] == 0.0 and pl["yaw_deg"] == 90.0
    zr = S2R.plate_z - C.touch_limits(C.load())["real_z_offset"]
    assert abs(pk["xyz_mm"][2] - (zr + 38.4 - 15.0)) < 0.11 and abs(pl["xyz_mm"][2] - (zr + 38.4 - 14.0)) < 0.11
    r13 = pk["xyz_mm"][2] - C.touch_limits(C.load())["pr21_z"]          # = the height find reports, minus the press
    assert abs(r13 - (S2R.plate_z + 38.4 - S2R.pr21_z - 15.0)) < 0.11, r13
    m = plan["bricks"]["moves"][0]
    assert abs(wrap(m["to"][2] - yaw0, 180) - 90) < 0.1 or abs(wrap(m["to"][2] - yaw0, 180) + 90) < 0.1
    assert pk["sheet_xy"] and pl["sheet_xy"] and plan["scene"]["parts"]
    hz = pk["xyz_mm"][2] + pk["approach_mm"]
    assert abs(hz - (pl["xyz_mm"][2] + pl["approach_mm"])) < 0.2          # one travel height
    r = dry(plan, "rotate")
    print(f"      rotate: dry run ok, est {plan['bricks']['summary']['est_real_s']} s real, R[15] 0 -> 90")
    # a turn that would hit the neighbour is refused
    w = world([("tan_D2_1", "D2", 110, 150, 0), ("tan_D2_2", "D2", 110, 245, 0)])
    try:
        BP.plan_rotate(w, "tan_D2_1", 90)
        raise AssertionError("must refuse")
    except BP.BrickPlanError as e:
        assert "taken by tan_D2_2" in str(e), e


def wrap(a, p):
    return BP.wrap(a, p)


def test_move_to_a_pose():
    w = world(ROWS)
    X, Y = S2R.to_robot(215, 120)
    plan = BP.plan_move(w, "tan_D2_3", X, Y, yaw=90.0)
    m = plan["bricks"]["moves"][0]
    assert m["to"] == [round(X, 1), round(Y, 1), 90.0] and abs(m["a_place"] - m["a_pick"] - m["turn"]) < 1e-6
    assert all(abs(a) <= 90 for s in plan["steps"] if s["op"] in ("pick", "place") for a in [s["yaw_deg"]])
    dry(plan, "move")


def test_stack_heights_and_tower_limits():
    w = world(ROWS)
    plan = BP.plan_stack(w, "tan_D2_2", "tan_D2_1")
    base_top = 38.4                                          # above the sheet as the cameras see it
    m = plan["bricks"]["moves"][0]
    assert m["on"] == ["tan_D2_1"] and abs(m["place_top"] - (base_top + 38.4)) < 0.01
    assert m["studs"][0]["engaged"] == 4
    lo = w.get("tan_D2_1")
    assert abs(wrap(m["to"][2] - lo.yaw, 180)) < 0.1 and math.hypot(m["to"][0] - lo.x, m["to"][1] - lo.y) < 0.1
    dry(plan, "stack")
    w = world(ROWS)
    plan = BP.plan_tower(w, 3, base="tan_D2_1")
    tops = [m["place_top"] for m in plan["bricks"]["moves"]]
    assert [round(t - base_top, 1) for t in tops] == [38.4, 76.8], tops
    assert plan["bricks"]["summary"]["travel_h"] <= 150.0
    dry(plan, "tower3")
    rows4 = ROWS[:3] + [("tan_D2_4", "D2", 110, 232, 0)]
    try:
        BP.plan_tower(world(rows4), 4, base="tan_D2_1")
        raise AssertionError("four D2 courses must be refused (top 153.6 > R[13] 150)")
    except BP.BrickPlanError as e:
        assert "150" in str(e), e
    try:                                                     # a D7 on two D2s: 153.6 as well
        BP.plan_build(world(rows4[:2] + [("tan_D7_1", "D7", 340, 70, 0)]),
                      {"origin": {"x": -189, "y": 400, "yaw": 0}, "placements": [
                          {"kind": "D2", "at": [0, 0]}, {"kind": "D2", "at": [0, 0]}, {"kind": "D7", "at": [0, 0]}]})
        raise AssertionError("must refuse")
    except BP.BrickPlanError as e:
        assert "150" in str(e) or "taken" in str(e) or "build area" in str(e), e


def test_travel_clearance_refuses_a_path_that_cannot_clear():
    # D7 (76.8 high) carried past a two-course D2 stack: bottom would need 77 + 6.8 + 76.8 + 10 = 170 > 150
    w = world([("tan_D2_1", "D2", 210, 150, 0), ("tan_D2_2", "D2", 330, 240, 0), ("tan_D7_1", "D7", 90, 230, 0)])
    BP.plan_stack(w, "tan_D2_2", "tan_D2_1")
    try:
        w.transfer(w.get("tan_D7_1"), *S2R.to_robot(320, 60), 0.0)
        w.steps()
        raise AssertionError("must refuse")
    except BP.BrickPlanError as e:
        assert "clear" in str(e) and "tan_D2" in str(e), e


def test_build_from_json_dry_run():
    rows = [("tan_D2_1", "D2", 110, 90, 10), ("tan_D2_2", "D2", 350, 255, 0), ("tan_D7_1", "D7", 110, 232, 0)]
    spec = {"name": "test wall", "origin": {"x": -199.0, "y": 441.0, "yaw": 90.0}, "placements": [
        {"kind": "D7", "at": [0, 80], "yaw": 0}, {"kind": "D2", "at": [0, 0], "yaw": 0},
        {"kind": "D2", "colour": "tan", "at": [32, 0], "yaw": 180}]}
    plan = BP.plan_build(world(rows), spec)
    mv = plan["bricks"]["moves"]
    assert [m["brick"] for m in mv] == ["tan_D7_1", "tan_D2_1", "tan_D2_2"] and mv[2]["on"] == ["tan_D2_1"]
    assert mv[2]["studs"][0]["engaged"] == 2                    # shifted one stud: half the studs engage
    dry(plan, "build")
    bad = dict(spec, placements=[{"kind": "D2", "at": [0, 0]}, {"kind": "D2", "at": [16, 0]}])
    try:
        BP.plan_build(world(rows), bad)
        raise AssertionError("an off-grid placement must be refused")
    except BP.BrickPlanError as e:
        assert "solid part" in str(e), e


def test_real_run_path_accepts_a_brick_plan_on_the_pretend_controller():
    """The REAL-run code path (gates, proof, deadman start, TOUCH2 R[14] / R[15], readback) driven against the
    PRETEND controller through the test hooks (loopback only), as tests/test_realarm.py does for other plans."""
    import re
    from realarm import gates as G
    from realarm.core import dryrun, real_run
    from realarm.pretend import PretendController
    from realarm.runlog import read as rd
    cfg = C.load()
    plan = BP.plan_rotate(world(ROWS), "tan_D2_1", 90)
    pf = os.path.join(TMP, "real_path.json")
    json.dump(plan, open(pf, "w"), indent=1)
    assert dryrun(pf, cfg, **QUIET)["ok"]
    dz = C.touch_limits(cfg)["real_z_offset"]

    class Flange:                                     # the real tool 1 reports the flange (see test_realarm._Flange)
        def __init__(self, r):
            self._r = r

        def state(self):
            st = dict(self._r.state())
            st["pose"] = list(st["pose"])
            st["pose"][2] += dz
            return st

        def _get(self, path):
            txt = self._r._get(path)
            if "POSREG" in path:
                txt = re.sub(r"(Z:\s*)(-?[\d.]+)", lambda m: f"{m.group(1)}{float(m.group(2)) + dz:.3f}", txt)
            return txt

        def __getattr__(self, n):
            return getattr(self._r, n)

    old = G.deadman_start
    G.deadman_start = lambda out=print, seconds=5: out("(test) deadman start: no countdown")
    try:
        with PretendController(cfg) as pc:
            r = real_run(pf, "pretend", cfg=cfg, out=lambda *a: None, read=lambda s: "", env={}, isatty=lambda: True,
                         robot_factory=lambda: Flange(pc.link()), deadman_start=True, vacuum="none")
            assert r["ok"], r
            ro_s = int(cfg["realarm"]["touch"]["pretend_ro"]["S"])
            assert pc.vc.port_RDO.get(ro_s) in (False, None, 0)          # let go at the end
    finally:
        G.deadman_start = old
    ev = rd(os.path.join(r["folder"], "log.jsonl"))
    r15 = [e.get("R15") for e in ev if e["kind"] == "readback"]
    assert 0.0 in r15 and 90.0 in r15 and max(e["err_mm"] for e in ev if e["kind"] == "readback") < 0.5, r15


# ------------------------------------------------------------------ command line and scripts
def test_cli_find_and_plan_on_saved_images():
    from realcam.__main__ import main
    from realcam import paths
    sc = [brick("D2", 120, 100, 20), brick("D2", 300, 200, -40), brick("D7", 320, 70, 5)]
    frames, _ = scene_images(sc, seed=21)
    files = {}
    for cam, img in frames.items():
        p = os.path.join(TMP, f"cli_{cam}.png")
        cv2.imwrite(p, img)
        files[cam] = p
    spec = ",".join(f"{k}={v}" for k, v in files.items())
    assert main(["locate", "--images", spec]) == 0
    paths.save("sheet2robot.json", REAL_S2R)
    assert main(["bricks", "find", "--images", spec]) == 0
    bj = sorted(glob.glob(os.path.join(TMP, "runs", "bricks_*", "bricks.json")))[-1]
    res = json.load(open(bj))
    assert sorted(b["kind"] for b in res["bricks"]) == ["D2", "D2", "D7"], res["bricks"]
    check_found(res, sc)
    out = os.path.join(TMP, "cli_rotate.json")
    assert main(["bricks", "plan", "rotate", "--deg", "90", "--out", out]) == 0
    dry(json.load(open(out)), "cli_rotate")
    out = os.path.join(TMP, "cli_stack.json")
    assert main(["bricks", "plan", "stack", "--count", "2", "--out", out]) == 0
    plan = json.load(open(out))
    assert len(plan["bricks"]["moves"]) == 1 and plan["bricks"]["moves"][0]["on"]
    dry(plan, "cli_stack")
    assert main(["bricks", "plan", "stack", "--count", "4", "--out", os.path.join(TMP, "no.json")]) == 2
    assert not os.path.exists(os.path.join(TMP, "no.json"))


def test_brick_scripts_crlf_ascii_and_gated():
    bats = sorted(glob.glob(os.path.join(ROOT, "scripts", "BRICK_*.bat")))
    assert [os.path.basename(b) for b in bats] == ["BRICK_FIND.bat", "BRICK_ROTATE_T1.bat", "BRICK_STACK_T1.bat"]
    for b in bats:
        data = open(b, "rb").read()
        data.decode("ascii")
        assert data.count(b"\r\n") == data.count(b"\n") > 0, b
        for w in (b'cd /d "%~dp0.."', b"if exist .venv\\Scripts\\activate.bat call .venv\\Scripts\\activate.bat",
                  b'set "PYTHONPATH=%CD%"', b"tools\\run_bricks.py", b"pause"):
            assert w in data, (b, w)
        assert b"--real" not in data, f"{b}: the real run is started only by tools/run_bricks.py after a dry run"
    src = open(os.path.join(ROOT, "tools", "run_bricks.py"), encoding="utf-8").read()
    i_dry, i_real = src.index('"dryrun", PLAN]'), src.index('"--real"')
    assert i_dry < i_real and "--deadman-start" in src and '"--vacuum", "none"' in src
    assert "sys.exit(rc)" in src.split("def step")[1].split("log(f\"bricks")[0]      # a failed step ends the run


def test_run_bricks_stops_before_the_robot_when_find_fails():
    env = dict(os.environ, REALCAM_DIR=os.path.join(TMP, "empty_cfg"), PYTHONPATH=ROOT)
    os.makedirs(env["REALCAM_DIR"], exist_ok=True)
    before = set(glob.glob(os.path.join(ROOT, "runs", "bricks_rotate_*.txt")))
    p = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "run_bricks.py"), "rotate", "90"], cwd=ROOT,
                       env=env, capture_output=True, text=True, timeout=120)
    assert p.returncode != 0, p.stdout
    assert "Nothing was sent to the robot" in p.stdout and "realarm run" not in p.stdout, p.stdout
    for f in set(glob.glob(os.path.join(ROOT, "runs", "bricks_rotate_*.txt"))) - before:
        os.remove(f)


TESTS = [test_box_corners_match_cube_corners, test_find_tan_bricks_d2_d7_at_various_yaws,
         test_find_bricks_with_lit_sides, test_white_bricks_off_by_default_and_found_on_a_dark_mat,
         test_wrist_choice_and_equivalent_turns, test_stud_grid_checks, test_plain_touch_is_refused,
         test_rotate_plan_and_dry_run,
         test_move_to_a_pose, test_stack_heights_and_tower_limits, test_travel_clearance_refuses_a_path_that_cannot_clear,
         test_build_from_json_dry_run, test_real_run_path_accepts_a_brick_plan_on_the_pretend_controller,
         test_cli_find_and_plan_on_saved_images, test_brick_scripts_crlf_ascii_and_gated,
         test_run_bricks_stops_before_the_robot_when_find_fails]


def main():
    ok = 0
    t0 = time.time()
    for f in TESTS:
        t = time.time()
        try:
            f()
            ok += 1
            print(f"PASS {f.__name__} ({time.time() - t:.1f} s)", flush=True)
        except Exception:
            print(f"FAIL {f.__name__}", flush=True)
            traceback.print_exc()
    print(f"{ok}/{len(TESTS)} passed ({time.time() - t0:.0f} s)")
    shutil.rmtree(TMP, ignore_errors=True)
    return 0 if ok == len(TESTS) else 1


if __name__ == "__main__":
    sys.exit(main())
