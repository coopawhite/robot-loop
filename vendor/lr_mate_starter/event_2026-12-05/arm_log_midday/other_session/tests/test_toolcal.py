"""realcam/toolcal.py + the calibrated cup offset in realcam/servo.py, without hardware.

  PYTHONPATH=. python tests/test_toolcal.py

Synthetic pole cameras (realcam/synth.py) see tool markers 48/49 on a bar whose midpoint is NOT over the cup
(OFF in the pair frame, like the real bar, 5 Dec) and which tilts (48 higher than 49).  A fake read-only robot
reader gives curpos (flange; tool 1 = flange) as the wrist turns.
1. Calibration from 3 poses at different wrist angles recovers the offset within 0.5 mm and both marker heights.
2. The CLI (guided prompts, --yes) backs up tool.json and writes cup_offset / marker heights / axis_offset.
3. --check: ~12 mm off before calibration (midpoint), under 0.5 mm after, at a pose and angle not calibrated.
4. HoverServo then converges the CUP onto the target (before: the midpoint, leaving the cup ~12 mm off); one
   marker alone still gives the cup; offsets learned to the midpoint are not used once calibrated.
5. --visible, --resolve, refused samples (arm moved, tool tilted), one-camera calibration, the .bat files.
Nothing here talks to a real robot or camera.
"""
from __future__ import annotations

import glob
import json
import math
import os
import sys
import tempfile
import time
import traceback

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
TMP = tempfile.mkdtemp(prefix="test_toolcal_")
os.environ["REALCAM_DIR"] = os.path.join(TMP, "cfg")
os.environ["REALCAM_RUNS"] = os.path.join(TMP, "runs")
os.makedirs(os.environ["REALCAM_DIR"], exist_ok=True)

import numpy as np                               # noqa: E402

from realcam import paths, servo, synth, toolcal  # noqa: E402
from realcam.calib import Sheet2Robot            # noqa: E402
from realcam.geometry import c920_estimate      # noqa: E402

K = np.array(c920_estimate(1920, 1080)["K"])
MODELS = {}
for _r in "AB":
    _R, _t = synth.pole_camera(_r)
    MODELS[_r] = {"K": K, "dist": np.zeros(5), "R": _R, "t": _t}

ZC = toolcal.cell_z()                     # 250.283 flange -> cup tip, sheet at -325 (kit frame)
SHEET_FLANGE_Z = ZC["sheet_kit_z"] + ZC["real_z_offset_mm"]       # -74.717: flange Z with the cup on the sheet
PR21 = (-189.485, 473.568)
R0 = 39.125                               # PR[21]'s wrist angle
OFF = (-11.9, 1.5)                        # cup = midpoint + a ex + b ey (pair frame), the thing to recover
ABOVE = 196.0                             # pair centre above the cup tip (mm)
DZ = 4.0                                  # marker 48 sits 4 mm higher than 49
SPACING = 80.0


def _s2r():
    d = {"phi_deg": 0.0, "t": [PR21[0] - 210.0, PR21[1] + 148.5], "plate_z": SHEET_FLANGE_Z,
         "pr21": [PR21[0], PR21[1], SHEET_FLANGE_Z, -180.0, 0.0, R0]}
    paths.save("sheet2robot.json", d)
    return Sheet2Robot(d)


S2R = _s2r()


class Arm:
    """The real arm as the cameras and the read-only link see it: flange pose; the cup on the flange axis."""

    def __init__(self, pose=None):
        self.pose = list(pose or [PR21[0], PR21[1], SHEET_FLANGE_Z + 60.0, -180.0, 0.0, R0])
        self.drift = 0.0                  # mm the arm "moves" between two curpos reads (refused samples)
        self.reads = 0

    def set(self, x=None, y=None, h=None, r=None, w=-180.0, p=0.0):
        P = self.pose
        self.pose = [P[0] if x is None else x, P[1] if y is None else y,
                     P[2] if h is None else SHEET_FLANGE_Z + h, w, p, P[5] if r is None else r]

    # RobotReader API (read only)
    def curpos(self):
        self.reads += 1
        p = list(self.pose)
        if self.drift and self.reads % 2 == 0:
            p[0] += self.drift
        return p

    def pr(self, index=21):
        return [PR21[0], PR21[1], SHEET_FLANGE_Z, -180.0, 0.0, R0]

    def scene(self, drop=()):
        """Tool markers where they really are (sheet frame) for this pose."""
        cup = S2R.to_sheet(self.pose[0], self.pose[1])
        h = self.pose[2] - SHEET_FLANGE_Z
        yaw = 20.0 - (self.pose[5] - R0)                  # the wrist turns the bar (sheet y is mirrored)
        tm = synth.tool_markers(cup, h, above=ABOVE, spacing=SPACING, yaw_deg=yaw, offset=OFF, dz=DZ)
        return [m for m in tm if m["id"] not in drop]


_seed = [0]


def frames_fn_for(arm, roles="AB", drop=()):
    def frames_fn():
        _seed[0] += 1
        tm = arm.scene(drop)
        fr = {r: synth.render(MODELS[r]["R"], MODELS[r]["t"], [], tool=tm, seed=_seed[0] * 7 + ord(r)) for r in roles}
        return fr, {r: {"fresh": True, "after_s": 0.0} for r in roles}
    return frames_fn


class FakeEyes:
    def __init__(self, arm, roles="AB", drop=()):
        self.frames = frames_fn_for(arm, roles, drop)

    def close(self):
        pass


def models_fn(frames):
    return {r: MODELS[r] for r in frames if r in MODELS}


POSES = [dict(x=PR21[0] + 5, y=PR21[1] - 8, h=60.0, r=R0 - 60.0),
         dict(x=PR21[0] - 10, y=PR21[1] + 4, h=80.0, r=R0),
         dict(x=PR21[0] + 12, y=PR21[1] + 10, h=50.0, r=R0 + 60.0)]


def _samples(arm, poses=POSES, roles="AB", n_frames=2):
    out = []
    for p in poses:
        arm.set(**p)
        out.append(toolcal.take_sample(arm, frames_fn_for(arm, roles), models_fn, n_frames))
    return out


def _true_cup_sheet(arm):
    return np.asarray(S2R.to_sheet(arm.pose[0], arm.pose[1]))


# ------------------------------------------------------------------ 1. calibration maths
def test_calibration_recovers_pair_offset_and_marker_heights():
    arm = Arm()
    res = toolcal.solve(_samples(arm), S2R, servo.tool_cfg())
    assert res["ok"] and res["n"] == 3, res
    assert math.hypot(res["v"][0] - OFF[0], res["v"][1] - OFF[1]) < 0.5, res["v"]
    assert res["spread_mm"] < 0.5 and res["rms_mm"] < 0.5, res
    assert res["angle_span_deg"] > 100, res["angle_span_deg"]
    h = res["marker_heights"]
    assert h["48"]["how"] == "triangulated" and abs(h["48"]["mm"] - (ABOVE + DZ / 2)) < 2.0, h
    assert abs(h["49"]["mm"] - (ABOVE - DZ / 2)) < 2.0, h
    assert abs(res["marker_above_cup_mm"] - ABOVE) < 2.0, res["marker_above_cup_mm"]
    bf = res["bias_fit"]
    assert bf["bias_mm"] < 0.5 and math.hypot(bf["v"][0] - OFF[0], bf["v"][1] - OFF[1]) < 0.5, bf
    assert not any("disagree" in w for w in res["warnings"]), res["warnings"]
    # one wrist angle only: still solved, but a warning says turn the wrist
    r1 = toolcal.solve(_samples(arm, [POSES[1]]), S2R, servo.tool_cfg())
    assert r1["ok"] and any("at least 3" in w for w in r1["warnings"]), r1
    # a constant camera/map bias (sheet2robot off by 2 mm) shows up in the bias fit, not as a tool problem
    off_map = Sheet2Robot(dict(S2R.d, t=[S2R.t[0] + 2.0, S2R.t[1]]))
    rb = toolcal.solve(_samples(arm), off_map, servo.tool_cfg())
    assert abs(rb["bias_fit"]["bias_mm"] - 2.0) < 0.5 and math.hypot(rb["bias_fit"]["v"][0] - OFF[0],
                                                                       rb["bias_fit"]["v"][1] - OFF[1]) < 0.5, rb


def test_bad_samples_are_refused():
    arm = Arm()
    arm.set(**POSES[0])
    arm.drift = 2.0                                   # moved between the curpos reads
    s = toolcal.take_sample(arm, frames_fn_for(arm), models_fn, 1)
    assert "moved" in toolcal.sample_problem(s)
    arm.drift = 0.0
    arm.set(w=-178.0)                                 # tool 2 deg off vertical
    s2 = toolcal.take_sample(arm, frames_fn_for(arm), models_fn, 1)
    assert "tilted" in toolcal.sample_problem(s2)
    arm.set(w=179.95, p=0.05)                         # +180 is the same as -180: fine
    assert toolcal.sample_problem(toolcal.take_sample(arm, frames_fn_for(arm), models_fn, 1)) is None
    r = toolcal.solve([s, s2], S2R, servo.tool_cfg())
    assert not r["ok"] and r["reason"] == "no usable samples"
    arm.set(w=-180.0, p=0.0)
    r = toolcal.solve([toolcal.take_sample(arm, frames_fn_for(arm, drop=(48, 49)), models_fn, 1)], S2R)
    assert not r["ok"] and "never both measured" in r["reason"], r


def test_cell_z_and_cup_height():
    assert abs(ZC["real_z_offset_mm"] - 250.283) < 1e-6 and abs(ZC["sheet_kit_z"] + 325.0) < 1e-6
    assert abs(toolcal.cup_height(-74.717)) < 1e-6 and abs(toolcal.cup_height(-14.717) - 60.0) < 1e-6
    pt = toolcal.known_point(S2R)
    assert np.allclose(pt["sheet_xy"], [210.0, 148.5]) and "PR[21]" in pt["name"]
    pt = toolcal.known_point(S2R, marker=14)
    assert np.allclose(S2R.to_robot(*pt["sheet_xy"]), pt["robot_xy"])


# ------------------------------------------------------------------ 2. the guided CLI writes tool.json
def _scripted(arm, poses, extra=("d",)):
    """input_fn for the guided prompts: before each Enter the 'operator' jogs to the next pose."""
    seq = list(poses)
    tail = list(extra)
    asked = []

    def inp(prompt):
        asked.append(prompt)
        if "jog" in prompt and seq:
            arm.set(**seq.pop(0))
            return ""
        return tail.pop(0) if tail else "q"
    return inp, asked


def _calibrate_cli(arm, extra_args=()):
    paths.save("tool.json", {"size_mm": 22.5, "marker_above_cup_mm": None, "note": "old file",
                             "axis_offset": {"48": {"v": [35.0, 0.0], "n": 5}}})
    inp, asked = _scripted(arm, POSES, ("d", "y"))
    log = os.path.join(TMP, "runs", "tool_calibrate.txt")
    rc = toolcal.main(["--frames", "2", "--log", log, *extra_args], reader=arm, eyes=FakeEyes(arm),
                      models_fn=models_fn, s2r=S2R, input_fn=inp)
    return rc, asked, log


def test_cli_calibrate_backs_up_and_saves():
    arm = Arm()
    for old in glob.glob(paths.cfg_path("tool.json.bak_*")):
        os.remove(old)
    rc, asked, log = _calibrate_cli(arm)
    assert rc == 0, rc
    assert any("Save this" in a for a in asked)
    baks = glob.glob(paths.cfg_path("tool.json.bak_*"))
    assert len(baks) == 1 and json.load(open(baks[0]))["note"] == "old file"
    t = paths.load("tool.json")
    assert t["note"] == "old file" and t["size_mm"] == 22.5                       # other keys kept
    co = t["cup_offset"]
    assert co["n"] == 3 and math.hypot(co["v"][0] - OFF[0], co["v"][1] - OFF[1]) < 0.5, co
    assert co["rms_mm"] < 0.5 and "pair" in co["frame"]
    assert abs(t["marker_above_cup_mm"] - ABOVE) < 2.0 and set(t["marker_above_cup_each"]) == {"48", "49"}
    assert set(t["axis_offset"]) == {"48", "49"} and all(e["to"] == "cup" for e in t["axis_offset"].values())
    txt = open(log, encoding="utf-8").read()
    assert "cup offset from the 48/49 midpoint" in txt and "saved" in txt
    runs = sorted(glob.glob(os.path.join(TMP, "runs", "toolcal_*", "samples.jsonl")))
    assert runs and len(open(runs[-1]).read().strip().splitlines()) == 3
    # quitting saves nothing
    before = open(paths.cfg_path("tool.json")).read()
    rc = toolcal.main(["--frames", "1"], reader=arm, eyes=FakeEyes(arm), models_fn=models_fn, s2r=S2R,
                      input_fn=lambda p: "q")
    assert rc == 1 and open(paths.cfg_path("tool.json")).read() == before
    # --no-save never writes
    inp, _ = _scripted(arm, POSES[:1], ("d",))
    rc = toolcal.main(["--frames", "1", "--no-save"], reader=arm, eyes=FakeEyes(arm), models_fn=models_fn, s2r=S2R,
                      input_fn=inp)
    assert rc == 0 and open(paths.cfg_path("tool.json")).read() == before


def test_resolve_saved_samples():
    arm = Arm()
    rc, _, _ = _calibrate_cli(arm)
    assert rc == 0
    f = sorted(glob.glob(os.path.join(TMP, "runs", "toolcal_*", "samples.jsonl")))[-1]
    samples = [toolcal.sample_from_json(json.loads(line)) for line in open(f)]
    r = toolcal.solve(samples, S2R)
    assert r["ok"] and math.hypot(r["v"][0] - OFF[0], r["v"][1] - OFF[1]) < 0.5, r
    assert toolcal.main(["--resolve", f, "--no-save"], s2r=S2R) == 0


# ------------------------------------------------------------------ 3. --check
def test_check_numbers_before_and_after():
    arm = Arm()
    paths.save("tool.json", {"size_mm": 22.5, "marker_above_cup_mm": ABOVE})
    arm.set(x=PR21[0] - 30, y=PR21[1] + 20, h=70.0, r=R0 + 25.0)           # not one of the calibration poses
    s = toolcal.take_sample(arm, frames_fn_for(arm), models_fn, 2)
    before = toolcal.check_sample(s, S2R)
    assert before["ok"] and not before["calibrated"], before
    assert abs(before["err_mm"] - math.hypot(*OFF)) < 1.0 and not before["good"], before      # the midpoint
    rc, _, _ = _calibrate_cli(arm)
    assert rc == 0
    arm.set(x=PR21[0] - 30, y=PR21[1] + 20, h=70.0, r=R0 + 25.0)
    s = toolcal.take_sample(arm, frames_fn_for(arm), models_fn, 2)
    after = toolcal.check_sample(s, S2R)
    assert after["ok"] and after["calibrated"] and after["good"] and after["err_mm"] < 0.5, after
    assert abs(after["midpoint_err_mm"] - math.hypot(*OFF)) < 1.0, after
    assert np.allclose(after["err_robot_xy"], [0, 0], atol=0.5), after
    # the CLI: one check, logged
    log = os.path.join(TMP, "runs", "tool_check.txt")
    arm.set(r=R0 - 45.0)
    assert toolcal.main(["--check", "--once", "--frames", "1", "--log", log], reader=arm, eyes=FakeEyes(arm),
                        models_fn=models_fn, s2r=S2R, input_fn=lambda p: "q") == 0
    txt = open(log, encoding="utf-8").read()
    assert "-> GOOD" in txt and "old midpoint answer" in txt, txt
    # markers not seen: says so, no crash
    blind = toolcal.check_sample(toolcal.take_sample(arm, frames_fn_for(arm, drop=(48, 49)), models_fn, 1), S2R)
    assert not blind["ok"] and "not seen" in blind["reason"]


# ------------------------------------------------------------------ 4. the servo converges the cup
def _servo_loop(arm, target_sheet, n_it=4):
    from realcam.servo import HoverServo
    hs = HoverServo({1: target_sheet}, s2r=S2R, grabber=lambda: frames_fn_for(arm)()[0], models_fn=models_fn,
                    z_sheet=-325.0, log_file=os.path.join(TMP, "servo.jsonl"), learn=False,
                    wrist=servo.WristModel("w_toolcal.json"))
    hows = []
    for it in range(n_it):
        kit = [arm.pose[0], arm.pose[1], arm.pose[2] - ZC["real_z_offset_mm"]]     # kit (cup-tip) frame
        res = hs.on_hover({"step": 1, "label": "pick hover", "pose": kit}, None, it, kit)
        assert res is not None
        hows.append(res["how"])
        if math.hypot(*res["corr"]) < 0.5:
            break
        arm.set(x=arm.pose[0] + res["corr"][0], y=arm.pose[1] + res["corr"][1])
    return np.linalg.norm(_true_cup_sheet(arm) - np.asarray(target_sheet)), hows


def test_servo_converges_cup_not_midpoint():
    target = (190.0, 160.0)
    start = dict(x=PR21[0] + 15, y=PR21[1] - 12, h=60.0, r=R0 + 40.0)
    arm = Arm()
    paths.save("tool.json", {"size_mm": 22.5, "marker_above_cup_mm": ABOVE})           # not calibrated
    arm.set(**start)
    err_old, hows = _servo_loop(arm, target)
    assert hows[0] == "both markers" and abs(err_old - math.hypot(*OFF)) < 1.0, (err_old, hows)   # midpoint on it
    rc, _, _ = _calibrate_cli(arm)
    assert rc == 0
    for r in (R0 + 40.0, R0 - 80.0):
        arm.set(**dict(start, r=r))
        err, hows = _servo_loop(arm, target)
        assert err < 1.0 and hows[0] == "both markers + cup offset", (r, err, hows)


def test_one_marker_uses_offset_to_the_cup():
    arm = Arm()
    rc, _, _ = _calibrate_cli(arm)
    assert rc == 0
    tc = servo.tool_cfg()
    for drop, keep in ((48, 49), (49, 48)):
        arm.set(x=PR21[0] + 20, y=PR21[1] - 5, h=70.0, r=R0 + 30.0)
        fr, _ = frames_fn_for(arm, drop=(drop,))()
        mk = servo.marker_points(fr, MODELS, arm.pose[2] - SHEET_FLANGE_Z, tc)
        assert set(mk) == {keep}, mk.keys()
        c = servo.cup_from_markers(mk, dict(tc), learn=False)
        assert c["how"] == f"marker {keep} + learned offset", c
        assert np.linalg.norm(c["xy"] - _true_cup_sheet(arm)) < 1.5, (c["xy"], _true_cup_sheet(arm))
    # an entry learned to the MIDPOINT is not used once a cup offset is calibrated (it is ~12 mm wrong) ...
    stale = dict(tc, axis_offset={"49": {"v": [40.0, 0.0], "n": 9}})
    assert servo.cup_from_markers({49: mk[49]} if 49 in mk else mk, stale, learn=False) is None
    # ... and is re-learned to the cup when both markers are seen
    fr, _ = frames_fn_for(arm)()
    mk2 = servo.marker_points(fr, MODELS, arm.pose[2] - SHEET_FLANGE_Z, tc)
    servo.cup_from_markers(mk2, stale, learn=True)
    assert stale["axis_offset"]["49"]["to"] == "cup" and stale["axis_offset"]["49"]["n"] == 1


def test_uncalibrated_servo_unchanged():
    """No cup_offset: the midpoint, exactly as before (tests/test_servo.py covers the rest)."""
    tm = synth.tool_markers((200.0, 150.0), 60.0, above=30.0, spacing=70.0, yaw_deg=10.0)
    fr = {r: synth.render(MODELS[r]["R"], MODELS[r]["t"], [], tool=tm, seed=3) for r in "AB"}
    tc = {"size_mm": 22.5, "marker_above_cup_mm": 30.0, "axis_offset": {}}
    c = servo.cup_from_markers(servo.marker_points(fr, MODELS, 60.0, tc), tc)
    assert c["how"] == "both markers" and math.hypot(c["xy"][0] - 200, c["xy"][1] - 150) < 1.0
    assert all(e["to"] == "midpoint" for e in tc["axis_offset"].values())


# ------------------------------------------------------------------ 5. --visible, one camera, scripts
def test_visible_report_and_cli():
    arm = Arm()
    arm.set(**POSES[1])
    fr, _ = frames_fn_for(arm)()
    rep = toolcal.visible_report(fr)
    for r in "AB":
        assert rep[r]["ok"] and set(rep[r]["tool"]) == {48, 49}, rep
        assert all(15 < px < 200 for px in rep[r]["tool"].values()), rep
        assert rep[r]["sheet_markers"] >= 8
    fr1, _ = frames_fn_for(arm, roles="A", drop=(48,))()
    rep1 = toolcal.visible_report(fr1)
    assert set(rep1["A"]["tool"]) == {49} and rep1["B"]["ok"] is False
    log = os.path.join(TMP, "runs", "marker_check.txt")
    assert toolcal.main(["--visible", "--once", "--log", log], eyes=FakeEyes(arm), input_fn=lambda p: "q") == 0
    txt = open(log, encoding="utf-8").read()
    assert "GOOD: both cameras see both markers" in txt, txt
    assert glob.glob(os.path.join(TMP, "runs", "toolcal_*", "visible_A.jpg"))


def test_one_camera_calibration_is_coarser_but_works():
    """Each marker seen by camera A only (as on 5 Dec): heights from single-marker poses, then known height."""
    arm = Arm()
    res = toolcal.solve(_samples(arm, roles="A"), S2R, servo.tool_cfg())
    assert res["ok"], res
    assert all(h["how"] == "single-marker pose" for h in res["marker_heights"].values())
    assert any("single-marker" in w for w in res["warnings"])
    assert math.hypot(res["v"][0] - OFF[0], res["v"][1] - OFF[1]) < 3.0, res["v"]


def test_toolcal_is_read_only():
    src = open(os.path.join(ROOT, "realcam", "toolcal.py"), encoding="utf-8").read()
    assert "realarm" not in src.replace("realarm/", "")             # no motion code imported
    for bad in ("set_reg", "write_reg", "move_linear", "urlopen", "requests"):
        assert bad not in src, bad
    from realcam.robotlink import RobotReader
    try:
        RobotReader("127.0.0.1")._get("/KAREL/write")
        raise AssertionError("RobotReader must refuse other pages")
    except PermissionError:
        pass


def test_bat_files():
    want = {"MARKER_CHECK.bat": "--visible", "TOOL_CALIBRATE.bat": "realcam.toolcal", "TOOL_CHECK.bat": "--check"}
    for name, arg in want.items():
        p = os.path.join(ROOT, "scripts", name)
        data = open(p, "rb").read()
        data.decode("ascii")
        assert b"\r\n" in data and data.count(b"\n") == data.count(b"\r\n"), name
        for w in (b'cd /d "%~dp0.."', b"PYTHONPATH=%CD%", b"pause", b"runs\\", arg.encode()):
            assert w in data, (name, w)
        assert b"--real" not in data and b"realarm" not in data, name
        assert b"activate.bat" in data


def main():
    tests = [(k, v) for k, v in globals().items() if k.startswith("test_") and callable(v)]
    bad = 0
    for name, fn in tests:
        t0 = time.time()
        try:
            fn()
            print(f"PASS {name} ({time.time() - t0:.1f} s)", flush=True)
        except Exception:
            bad += 1
            print(f"FAIL {name}")
            traceback.print_exc()
    print(f"{len(tests) - bad}/{len(tests)} passed")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
