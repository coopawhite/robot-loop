"""Tests for the issue #21 pack.  No robot, no camera: positions come from --pose, pictures from snap.py --fake.

Run from the robot_lab folder:  .venv\\Scripts\\python.exe -m pytest -q issue21\\tests
Without pytest:                 .venv\\Scripts\\python.exe issue21\\tests\\test_issue21.py
"""
import json
import re
import shlex
import subprocess
import sys
from pathlib import Path

try:
    import pytest
except ImportError:                                 # the Dell's .venv may not have pytest: see the runner at the end
    class pytest:                                   # noqa: N801 -- just enough of pytest.approx
        class approx:
            def __init__(self, v, abs=1e-6):
                self.v, self.tol = v, abs

            def __eq__(self, o):
                return abs(o - self.v) <= max(self.tol, 1e-6 * abs(self.v))

HERE = Path(__file__).resolve().parents[1]          # issue21/
ROOT = HERE.parent                                  # robot_lab/
sys.path.insert(0, str(HERE))
import build_answers as B  # noqa: E402
import i21common as C  # noqa: E402
import make_bats as M  # noqa: E402
import record as R  # noqa: E402

CFG = C.load_config()
SZ = C.sheet_z(CFG)                                 # -74.717
TR = C.taught_r(CFG)                                # 39.125


def pose(x, y, h=0.0, r=TR, w=-180.0, p=0.0):
    return f"--pose={x},{y},{SZ + h},{w},{p},{r}"


def rec(tmp_path, *args, answers=None):
    argv = ["--session", str(tmp_path / "session.json")] + list(args)
    if answers is not None:
        argv = ["--answers", answers] + argv
    return R.main(argv)


def session(tmp_path):
    return json.loads((tmp_path / "session.json").read_text())


def json_block(md: str):
    m = re.search(r"```json\n(.*?)\n```", md, re.S)
    assert m, md
    return json.loads(m.group(1))


# ------------------------------------------------------------------ reading the controller's page
def test_parse_curpos_ignores_group_and_reads_all_six():
    txt = ("Current position:\n  GROUP: 1   CONFIG: N U T, 0, 0, 0\n  X:  -189.485   Y:   473.568   Z:   -74.717\n"
           "  W:  -180.000   P:     0.000   R:    39.125\n")
    assert C.parse_curpos(txt) == [-189.485, 473.568, -74.717, -180.0, 0.0, 39.125]


def test_no_pose_and_no_robot_saves_nothing(tmp_path):
    rc = R.main(["--session", str(tmp_path / "s.json"), "--host", "127.0.0.1:9", "spot", "stack"])
    assert rc == 1 and not (tmp_path / "s.json").exists()
    assert "Not saved" in (tmp_path / "last.txt").read_text()


# ------------------------------------------------------------------ section 6 spots
def test_spot_good_is_saved_without_warning(tmp_path):
    assert rec(tmp_path, "spot", "stack", pose(-189.5, 473.6, 0.4)) == 0
    s = session(tmp_path)["spots"]["stack"]
    assert (s["x"], s["y"], s["r"]) == (-189.5, 473.6, TR)
    assert s["warnings"] == []


def test_spot_height_tilt_and_box_warnings(tmp_path):
    assert rec(tmp_path, "spot", "free1", pose(-100, 400, 5.0)) == 2
    assert "above the sheet" in session(tmp_path)["spots"]["free1"]["warnings"][0]
    assert rec(tmp_path, "spot", "free2", pose(-300, 600, 0, w=-178.5)) == 2
    assert "tilted" in session(tmp_path)["spots"]["free2"]["warnings"][0]
    assert rec(tmp_path, "spot", "free3", pose(140, 600)) == 2            # inside TOUCH2, outside the old box
    assert "old box" in session(tmp_path)["spots"]["free3"]["warnings"][0]
    assert rec(tmp_path, "spot", "free4", pose(200, 600)) == 2            # outside TOUCH2
    assert "outside TOUCH2" in session(tmp_path)["spots"]["free4"]["warnings"][0]


def test_spot_spacing_rule(tmp_path):
    assert rec(tmp_path, "spot", "stack", pose(-200, 450)) == 0
    # 200 mm apart in X, same angle: 72 mm between edges (long side along X) or 136 mm (along Y): fine
    assert rec(tmp_path, "spot", "free1", pose(0, 450)) == 0
    # 150 mm apart in Y: 86 mm or only 22 mm -> warned (worst case, the long side's direction is not known)
    assert rec(tmp_path, "spot", "free2", pose(-200, 600)) == 2
    s = session(tmp_path)["spots"]
    assert C.brick_gap(s["stack"], s["free2"], CFG) == pytest.approx(150 - 128)
    assert any("between brick edges at free2 and stack" in w for w in s["free2"]["warnings"])
    # 110 mm apart in X, one brick turned 90 degrees: 110 - 64 - 32 = 14 mm either way
    assert rec(tmp_path, "spot", "free3", pose(-310, 450, r=TR + 90)) == 2
    s = session(tmp_path)["spots"]
    assert C.brick_gap(s["stack"], s["free3"], CFG) == pytest.approx(14, abs=0.5)


def test_spot_rerecord_replaces_and_r_is_folded(tmp_path):
    rec(tmp_path, "spot", "stack", pose(-200, 450, r=TR + 170))           # same brick angle as -10
    s = session(tmp_path)["spots"]["stack"]
    assert s["r"] == pytest.approx(TR - 10) and s["r_raw"] == pytest.approx(TR + 170)
    rec(tmp_path, "spot", "stack", pose(-210, 450))
    assert session(tmp_path)["spots"]["stack"]["x"] == -210
    assert len(session(tmp_path)["log"]) == 2


def test_gap_geometry():
    a = C.rect(0, 0, 0, (128, 64))
    assert C.edge_gap(a, C.rect(168, 0, 0, (128, 64))) == pytest.approx(40)
    assert C.edge_gap(a, C.rect(100, 0, 0, (128, 64))) == 0.0
    assert C.edge_gap(a, C.rect(0, 104, 0, (128, 64))) == pytest.approx(40)
    assert C.edge_gap(a, C.rect(0, 0, 90, (128, 64))) == 0.0


def test_unknown_spot_saves_nothing(tmp_path):
    assert rec(tmp_path, "spot", "free9", pose(0, 400)) == 1
    assert not (tmp_path / "session.json").exists()


# ------------------------------------------------------------------ section 7 bricks
def test_brick_heights_by_level(tmp_path):
    k, y = CFG["kinds"]["khaki_tall_2x4"], CFG["kinds"]["yellow_2x4"]
    assert rec(tmp_path, "brick", "tower_3", "khaki_tall_2x4", "0", "--n", "1", pose(-200, 450, k)) == 0
    assert rec(tmp_path, "brick", "tower_3", "khaki_tall_2x4", "1", "--n", "2", pose(-201, 451, 2 * k + 1)) == 0
    assert rec(tmp_path, "brick", "tower_3", "yellow_2x4", "2", "--n", "3", pose(-200, 450, 2 * k + y + 6)) == 2
    b = session(tmp_path)["bricks"]["tower_3"]
    assert b["3"]["expected_top_mm"] == pytest.approx(2 * k + y)
    assert "above the top" in b["3"]["warnings"][0]


def test_brick_off_the_brick_below_and_wrong_slot(tmp_path):
    k = CFG["kinds"]["khaki_tall_2x4"]
    rec(tmp_path, "brick", "tower_2", "khaki_tall_2x4", "0", "--n", "1", pose(-200, 450, k))
    assert rec(tmp_path, "brick", "tower_2", "khaki_tall_2x4", "1", "--n", "2", pose(-170, 450, 2 * k)) == 2
    assert "off the centre" in session(tmp_path)["bricks"]["tower_2"]["2"]["warnings"][0]
    assert rec(tmp_path, "brick", "khaki_1", "yellow_2x4", "0", "--n", "1", pose(-200, 450, 38.4)) == 2
    assert rec(tmp_path, "brick", "nope", "yellow_2x4", "0", pose(-200, 450, 38.4)) == 1


def test_brick_without_n_fills_free_slots(tmp_path):
    y = CFG["kinds"]["yellow_2x4"]
    assert rec(tmp_path, "brick", "scatter", "yellow", "0", pose(-300, 300, y)) == 0
    assert rec(tmp_path, "brick", "scatter", "yellow", "0", pose(-100, 300, y)) == 0
    assert rec(tmp_path, "brick", "scatter", "yellow", "0", pose(-100, 600, y)) == 1     # only two yellows
    assert sorted(session(tmp_path)["bricks"]["scatter"]) == ["1", "2"]


def test_same_copies_covered_tower_bricks(tmp_path):
    k, y = CFG["kinds"]["khaki_tall_2x4"], CFG["kinds"]["yellow_2x4"]
    rec(tmp_path, "brick", "tower_2", "khaki", "0", "--n", "1", pose(-200, 450, k))
    rec(tmp_path, "brick", "tower_2", "khaki", "1", "--n", "2", pose(-200, 450, 2 * k))
    assert rec(tmp_path, "same", "tower_2", "tower_3") == 0
    assert rec(tmp_path, "brick", "tower_3", "yellow", "2", "--n", "3", pose(-200, 450, 2 * k + y)) == 0
    assert rec(tmp_path, "same", "tower_3", "tower_4") == 0
    b = session(tmp_path)["bricks"]
    assert sorted(b["tower_4"]) == ["1", "2", "3"] and b["tower_4"]["3"]["copied_from"] == "tower_3 brick 3"
    assert rec(tmp_path, "same", "tower_3", "tower_4") == 1              # nothing left to fill
    assert rec(tmp_path, "same", "yellow_1", "tower_4") == 1             # nothing recorded


# ------------------------------------------------------------------ section 2 hover, section 5 suction
def test_hover300(tmp_path):
    assert rec(tmp_path, "hover300", pose(-200, 450, 300), answers="y") == 0
    h = session(tmp_path)["hover300"]
    assert h["clear"] is True and h["height_mm"] == pytest.approx(300)
    assert rec(tmp_path, "hover300", pose(-200, 450, 250), answers="n") == 2
    assert session(tmp_path)["hover300"]["clear"] is False


def test_suction_reads_seat_press_from_the_arm(tmp_path):
    rc = rec(tmp_path, "suction", "yellow", pose(-200, 450, 77.0), pose(-200, 450, 74.0),
             answers="y,y,10,5,k,y,79")
    assert rc == 0
    s = session(tmp_path)["suction"]["yellow_2x4"]
    assert {k: s[k] for k in B.SUCTION_KEYS} == {"lifts": True, "holds_fast_move": True, "cup_room_long_mm": 10.0,
                                                  "cup_room_across_mm": 5.0, "seat_press_mm": 3.0, "seats": True,
                                                  "mass_g": 79.0}


def test_suction_no_lift_no_seat_no_scale(tmp_path):
    rc = rec(tmp_path, "suction", "khaki_tall_2x4", pose(-200, 450, 154), answers="n,k,n,")
    assert rc == 0
    s = session(tmp_path)["suction"]["khaki_tall_2x4"]
    assert s["lifts"] is False and s["holds_fast_move"] is False and s["cup_room_long_mm"] is None
    assert s["seats"] is False and s["seat_press_mm"] is None and s["mass_g"] is None


def test_suction_q_saves_nothing(tmp_path):
    assert rec(tmp_path, "suction", "yellow", pose(0, 400), answers="y,q") == 1
    assert not (tmp_path / "session.json").exists()


# ------------------------------------------------------------------ build_answers shapes
ISSUE_SHAPES = {
    2: {"touch2_line9_mm": 0, "hover_300_clear": True},
    3: {"cam_a": {"device": 0, "backend": "DSHOW", "autofocus_off": True, "focus_set": True},
        "cam_b": {"device": 0, "backend": "DSHOW", "autofocus_off": True, "focus_set": True}, "focus_hunts": False},
    5: {"yellow_2x4": {"lifts": True, "holds_fast_move": True, "cup_room_long_mm": 0, "cup_room_across_mm": 0,
                       "seat_press_mm": 0, "seats": True, "mass_g": None},
        "khaki_tall_2x4": {"lifts": True, "holds_fast_move": True, "cup_room_long_mm": 0, "cup_room_across_mm": 0,
                           "seat_press_mm": 0, "seats": True, "mass_g": None}},
    6: {"stack": {"x": 0, "y": 0, "r": 0}, "free": [{"x": 0, "y": 0, "r": 0}] * 4},
}


def same_shape(a, b):
    if isinstance(b, dict):
        return isinstance(a, dict) and set(a) == set(b) and all(same_shape(a[k], b[k]) for k in b)
    if isinstance(b, list):
        return isinstance(a, list) and len(a) == len(b) and all(same_shape(x, y) for x, y in zip(a, b))
    return True


def test_empty_session_says_nothing_recorded(tmp_path):
    out = tmp_path / "answers"
    B.build(tmp_path / "none.json", tmp_path / "pics", out)
    for n in (3, 5, 6, 7):
        assert "Nothing recorded yet" in (out / f"section_{n}.md").read_text()
    s2 = json_block((out / "section_2.md").read_text())
    assert s2 == {"touch2_line9_mm": 500}                       # hover not tested: left out, not invented
    assert json.loads((out / "positions.json").read_text()) == {"cameras": {"cam_a": 1, "cam_b": 2}, "shots": {}}
    assert not (out / "section_4.md").exists()
    for f in out.glob("section_*.md"):
        assert f.read_text().startswith("**DRAFT")


def full_session(tmp_path):
    for i, (name, x, y) in enumerate([("stack", -200, 450), ("free1", 0, 300), ("free2", 0, 600),
                                      ("free3", -400, 300), ("free4", -400, 620)]):
        rec(tmp_path, "spot", name, pose(x, y))
    rec(tmp_path, "hover300", pose(-200, 450, 300), answers="y")
    rec(tmp_path, "suction", "yellow", pose(0, 0, 77), pose(0, 0, 75), answers="y,y,10,5,k,y,79")
    rec(tmp_path, "suction", "khaki", pose(0, 0, 154), pose(0, 0, 151.5), answers="y,n,15,10,k,y,")
    for shot, slots in CFG["shots"].items():
        for n, (kind, level) in enumerate(slots, 1):
            top = C.expected_top(kind, level, CFG, [k for k, lv in slots if lv < level])
            x = -200 if shot.startswith("tower") else -350 + 150 * (n - 1)
            rec(tmp_path, "brick", shot, kind, str(level), "--n", str(n), pose(x, 450, top))


def test_full_session_shapes(tmp_path):
    full_session(tmp_path)
    pics = tmp_path / "pics"
    for shot in CFG["shots"]:
        assert subprocess.call([sys.executable, str(HERE / "snap.py"), shot, "cam_a:1,cam_b:2", "--fake",
                                "--out", str(pics)], stdout=subprocess.DEVNULL) == 2   # fake device 1 refuses focus
    for _ in range(3):
        subprocess.call([sys.executable, str(HERE / "snap.py"), "ids", "0,1,2,3", "--fake", "--out", str(pics)],
                        stdout=subprocess.DEVNULL)
    out = tmp_path / "answers"
    B.build(tmp_path / "session.json", pics, out, include_fake=True)
    for n, shape in ISSUE_SHAPES.items():
        got = json_block((out / f"section_{n}.md").read_text())
        assert same_shape(got, shape), (n, got)
    s5 = json_block((out / "section_5.md").read_text())
    assert s5["yellow_2x4"]["seat_press_mm"] == 2.0 and s5["khaki_tall_2x4"]["mass_g"] is None
    s3 = json_block((out / "section_3.md").read_text())
    assert s3["cam_a"]["device"] == 1 and s3["cam_a"]["focus_set"] is False and s3["cam_b"]["focus_set"] is True
    assert s3["focus_hunts"] is False
    assert "focus **0**" in (out / "section_3.md").read_text()
    pos = json.loads((out / "positions.json").read_text())
    assert pos["cameras"] == {"cam_a": 1, "cam_b": 2}
    assert set(pos["shots"]) == set(CFG["shots"])
    assert pos["shots"]["empty"] == []
    assert [b["level"] for b in pos["shots"]["tower_4"]] == [0, 1, 2, 3]
    for entries in pos["shots"].values():
        for b in entries:
            assert set(b) == {"kind", "x", "y", "r", "level"}
    assert json_block((out / "section_7.md").read_text()) == pos
    assert json_block((out / "section_2.md").read_text()) == {"touch2_line9_mm": 500, "hover_300_clear": True}


def test_partial_shots_left_out_of_positions(tmp_path):
    rec(tmp_path, "brick", "tower_2", "khaki", "0", "--n", "1", pose(-200, 450, 76.8))
    pics = tmp_path / "pics"
    subprocess.call([sys.executable, str(HERE / "snap.py"), "tower_2", "cam_a:2,cam_b:4", "--fake", "--out",
                     str(pics)], stdout=subprocess.DEVNULL)
    out = tmp_path / "a"
    B.build(tmp_path / "session.json", pics, out)
    assert json.loads((out / "positions.json").read_text())["shots"] == {}
    assert "tower_2: bricks not recorded: 2" in (out / "section_7.md").read_text()


# ------------------------------------------------------------------ the launchers
def bat_commands():
    out = {}
    for name, text in M.all_bats(CFG).items():
        lines = [ln for ln in text.splitlines() if ln.startswith(".venv") and "build_answers.py >nul" not in ln]
        assert len(lines) == 1, name
        out[name] = lines[0]
    return out


def test_bats_on_disk_match_config_and_are_crlf():
    on_disk = {p.name: p.read_bytes() for p in (HERE / "bat").glob("*.bat")}
    want = M.all_bats(CFG)
    assert set(on_disk) == set(want)
    for name, data in on_disk.items():
        assert data.replace(b"\r\n", b"").count(b"\n") == 0, name
        assert data.decode("ascii").replace("\r\n", "\n") == want[name]
        assert 'cd /d "%~dp0..\\.."' in want[name]
    shots = sum(len(v) for v in CFG["shots"].values())
    assert len([n for n in want if n.startswith("BRICK_")]) == shots == 19


def test_every_bat_command_runs_here(tmp_path):
    """Runs each launcher's Python line (Windows paths turned into this OS's) with --pose / --fake / --answers."""
    feed = {"HOVER300.bat": "y", "SUCTION_yellow.bat": "y,y,10,5,k,y,79", "SUCTION_khaki.bat": "y,y,15,10,k,n,"}
    results = {}
    for name, line in bat_commands().items():
        args = shlex.split(line.replace("\\", "/"))
        script = ROOT / args[1]
        rest = args[2:]
        if script.name == "snap.py":
            rest += ["--fake", "--out", str(tmp_path / "pics")]
        elif script.name == "record.py" and rest[0] == "same":
            d = tmp_path / name                      # its own session: just the smaller tower recorded
            d.mkdir()
            for n, (kind, level) in enumerate(CFG["shots"][rest[1]], 1):
                rec(d, "brick", rest[1], kind, str(level), "--n", str(n), pose(-200, 450, C.expected_top(kind, level, CFG)))
            rest += ["--session", str(d / "session.json")]
        elif script.name == "record.py":
            rest += ["--session", str(tmp_path / "session.json")]
            if rest[0] == "brick":
                kind, level = rest[2], int(rest[3])
                rest.append(pose(-200, 450, C.expected_top(kind, level, CFG)))
            elif rest[0] != "show":
                rest.append(pose(-200 + 10 * len(results), 450, 300 if rest[0] == "hover300" else 0))
            if name in feed:
                rest += ["--answers", feed[name]]
        else:
            rest += ["--session", str(tmp_path / "session.json"), "--pictures", str(tmp_path / "pics"),
                     "--out", str(tmp_path / "answers")]
        p = subprocess.run([sys.executable, str(script)] + rest, cwd=ROOT, capture_output=True, text=True)
        results[name] = p.returncode
        assert p.returncode in (0, 2), (name, p.stdout, p.stderr)
        if not name.startswith("SUCTION"):          # the suction walk-through asks seven short questions
            assert len([ln for ln in p.stdout.splitlines() if ln.strip()]) <= 6, (name, p.stdout)
    assert len(results) == len(M.all_bats(CFG))


if __name__ == "__main__":                          # plain runner, no pytest needed
    import inspect
    import tempfile
    import traceback
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    bad = 0
    for n, f in tests:
        try:
            if "tmp_path" in inspect.signature(f).parameters:
                with tempfile.TemporaryDirectory() as d:
                    f(Path(d))
            else:
                f()
            print(f"PASS {n}")
        except Exception:                           # noqa: BLE001
            bad += 1
            print(f"FAIL {n}")
            traceback.print_exc()
    print(f"{len(tests) - bad}/{len(tests)} passed")
    sys.exit(1 if bad else 0)
