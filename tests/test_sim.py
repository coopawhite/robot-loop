import io
import json
import math
import tarfile
from dataclasses import replace
from itertools import pairwise
from pathlib import Path

import numpy as np
import pytest

from robot_loop.adapters import block_file
from robot_loop.adapters.antioch import extract, keep_rows
from robot_loop.adapters.isaac import touch
from robot_loop.adapters.isaac.kinematics import ik, load_arm, tool_down
from robot_loop.adapters.isaac.touch import (
    LIMITS,
    PR21,
    grips,
    inside_limits,
    lip_world,
    straight_line,
)
from robot_loop.adapters.local import upload

ROOT = Path(__file__).resolve().parents[1]
MEASURED = ROOT / "vendor/lr_mate_starter/event_2026-12-05/cell"
CELL = MEASURED / "urdf/lrmate200ic5l_cell.urdf"


@pytest.fixture(scope="module")
def arm():
    return load_arm(CELL)


@pytest.fixture(scope="module")
def home(arm):
    j1 = math.atan2(PR21["y"], PR21["x"])
    return ik(
        arm,
        np.array(lip_world(PR21["x"], PR21["y"], 100.0)) / 1000,
        tool_down(0),
        [j1, -0.1, -1.0, 0, -0.68, -j1],
    )


def test_forward_kinematics_puts_the_cup_on_pr21(arm):
    import json

    for s in json.loads((MEASURED / "fk_check.json").read_text())["solutions"]:
        tip_mm = arm.fk(np.radians(s["q_urdf_deg"]))[:3, 3] * 1000
        assert np.linalg.norm(tip_mm - s["cup_tip_fk_mm"]) < 0.01


def test_ik_points_the_cup_down_at_the_target(arm, home):
    t = arm.fk(home)
    assert np.allclose(
        t[:3, 3] * 1000, lip_world(PR21["x"], PR21["y"], 100.0), atol=0.01
    )
    assert np.allclose(t[:3, 2], [0, 0, -1], atol=1e-4)


def test_jacobian_matches_how_the_cup_tip_moves(arm, home):
    h = 1e-7
    moved = [
        (arm.fk(home + h * np.eye(6)[i])[:3, 3] - arm.fk(home)[:3, 3]) / h
        for i in range(6)
    ]
    assert np.allclose(arm.jacobian(home)[:3], np.column_stack(moved), atol=1e-5)


def test_a_square_is_reachable_and_an_outside_target_is_not(arm, home):
    corners = [
        lip_world(x, y, 100.0)
        for x, y in [(-240, 420), (-140, 420), (-140, 520), (-240, 520), (-240, 420)]
    ]
    q = home
    for a, b in pairwise(corners):
        path = straight_line(arm, a, 0, b, 0, q)
        assert path is not None
        q = path[-1]
    assert np.allclose(arm.fk(q)[:3, 3] * 1000, corners[0], atol=0.01)
    assert straight_line(arm, corners[0], 0, lip_world(-505, 695, 300), 0, q) is None


def test_limit_box_matches_the_pretend_controller():
    import sys

    sys.path.insert(0, str(ROOT / "vendor/lr_mate_starter/python"))
    import fake_robot

    assert fake_robot.LIMITS == LIMITS
    assert {k: fake_robot.PR21[k] for k in PR21} == PR21
    assert inside_limits(-189, 473, 100, 0) and not inside_limits(200, 473, 100, 0)


KINDS = block_file.load()
YELLOW = KINDS["yellow_2x4_1"]
LONG_ROOM = replace(YELLOW, cup_room_along=20.0, cup_room_across=10.2)
TOP = 60.0


@pytest.mark.parametrize(
    ("offset", "yaw", "lifts"),
    [
        ((15, 0), 0, True),
        ((0, 15), 0, False),
        ((0, 15), 90, True),
        ((15, 0), 90, False),
        ((0, 10), 0, True),
        ((21, 0), 0, False),
        ((15, 8), 0, False),
    ],
    ids=["along", "across_too_far", "along_turned", "across_turned", "across", "along_too_far", "diagonal"],
)
def test_suction_needs_the_lip_within_the_cup_room_along_and_across_the_brick(offset, yaw, lifts):
    assert grips((-200 + offset[0], 300 + offset[1], TOP - 5), (-200, 300, 30), yaw, TOP, LONG_ROOM, 0.0) is lifts


@pytest.mark.parametrize(("seals", "lifts"), [(False, False), (True, True)])
def test_a_stud_top_under_the_lip_breaks_the_seal_unless_it_seals(monkeypatch, seals, lifts):
    monkeypatch.setattr(touch, "STUD_TOP_SEALS", seals)
    wide = replace(YELLOW, cup_room_along=40.0)
    assert grips((-200, 300, TOP - 5), (-200, 300, 30), 0, TOP, wide, 0.0)
    assert grips((-170, 300, TOP - 5), (-200, 300, 30), 0, TOP, wide, 0.0) is lifts


@pytest.mark.parametrize("name", sorted(KINDS))
@pytest.mark.parametrize("yaw", [0, 90])
def test_each_brick_in_blocks_json_lifts_within_its_own_cup_room(name, yaw):
    k = KINDS[name]
    across = math.radians(yaw + 90)
    for room, lifts in [(k.cup_room_across - 0.1, True), (k.cup_room_across + 0.1, False)]:
        lip = (-200 + room * math.cos(across), 300 + room * math.sin(across), TOP - 5)
        assert grips(lip, (-200, 300, 30), yaw, TOP, k, 0.0) is lifts


@pytest.mark.parametrize(("lip_z", "tilt"), [(TOP - 5, 20.0), (TOP + 10, 0.0), (TOP - 40, 0.0)])
def test_suction_needs_a_flat_top_inside_the_plungers_travel(lip_z, tilt):
    assert grips((-200, 300, TOP - 5), (-200, 300, 30), 0, TOP, YELLOW, 0.0)
    assert not grips((-200, 300, lip_z), (-200, 300, 30), 0, TOP, YELLOW, tilt)


@pytest.mark.parametrize(
    ("extra", "room"), [({}, (10.2, 10.2)), ({"cup_room_along_mm": 20.0, "cup_room_across_mm": 9.0}, (20.0, 9.0))]
)
def test_the_cup_room_along_and_across_comes_from_blocks_json(extra, room):
    d = json.loads(block_file.PATH.read_text())["blocks"][0] | extra
    k = block_file.from_dict(d)
    assert (k.cup_room_along, k.cup_room_across) == room


class Sink:
    def __init__(self):
        self.keys = []

    def put(self, key, body, content_type):
        self.keys.append(key)


def test_sync_uploads_each_bundle_with_its_manifest_last(tmp_path):
    archive = tmp_path / "bundles.tar.gz"
    with tarfile.open(archive, "w:gz") as tar:
        for name, body in [
            ("telemetry/raw/sim/2026-12-04/a/episode.json", b"{}"),
            ("telemetry/raw/sim/2026-12-04/a/images/before-cam_a.jpg", b"jpg"),
            ("telemetry/raw/sim/2026-12-04/a/manifest.json", b"{}"),
            ("runs/sim/run1.jsonl", b"{}\n"),
        ]:
            info = tarfile.TarInfo(name)
            info.size = len(body)
            tar.addfile(info, io.BytesIO(body))
    folder = extract(archive, tmp_path / "unpacked")
    sink = Sink()
    assert upload(folder / "telemetry", sink) == (1, 0)
    assert sink.keys[-1] == "raw/sim/2026-12-04/a/manifest.json"
    assert len(sink.keys) == 3
    assert [p.name for p in keep_rows(folder, tmp_path / "runs")] == ["run1.jsonl"]


@pytest.mark.parametrize("name, key", [("cam_a", "A"), ("cam_b", "B")])
def test_sim_camera_points_where_the_measured_cell_points_it(name, key):
    import xml.etree.ElementTree as ET

    from scipy.spatial.transform import Rotation

    joints = {j.find("child").get("link"): j for j in ET.parse(CELL).getroot().iter("joint")}
    turn, link = Rotation.identity(), f"{name}_usd"
    while link != "fanuc_world":
        joint = joints[link]
        turn = Rotation.from_euler("xyz", [float(v) for v in joint.find("origin").get("rpy").split()]) * turn
        link = joint.find("parent").get("link")
    measured = json.loads((ROOT / "vendor/lr_mate_starter/event_2026-12-05/cell/cell_measured.json").read_text())
    w, x, y, z = measured["cameras"][key]["extrinsics"]["usd_camera"]["quat_wxyz_world_from_cam_usd"]
    assert (turn.inv() * Rotation.from_quat([x, y, z, w])).magnitude() < 1e-3


def test_a_sim_attempt_publishes_both_cameras_calibration_and_frames():
    from types import SimpleNamespace

    from robot_loop.adapters.isaac.body import SimBody
    from robot_loop.adapters.kit import cameras
    from robot_loop.domain.bundle import files, with_images
    from robot_loop.domain.mcap_episode import topics
    from robot_loop.domain.model import Block, Correction, Episode, Target

    body = SimBody.__new__(SimBody)
    body.sim = SimpleNamespace(setups={c.name: c for c in cameras(ROOT / "calibration/cameras")})
    ep = Episode("e", "sim", 0, "2026-12-05T00:00:00+00:00", Block("red", "cube", 0, 0, 0, 0), Target(0, 0),
                 Correction(), "placed")
    [mcap] = [body for key, body, _ in files(with_images(ep, {}, body.camera_setups())) if key.endswith(".mcap")]
    assert {"/camera/cam_a/calibration", "/camera/cam_b/calibration", "/tf"} <= set(topics(mcap))


def test_a_sim_batch_registers_the_sheet_off_by_the_noise_models_residual():
    import random

    from robot_loop.adapters.isaac.body import sight
    from robot_loop.domain import camera

    setups = {c: camera.from_dict(json.loads((ROOT / f"calibration/cameras/{c}.json").read_text())) for c in ("cam_a", "cam_b")}
    shifts = [v for seed in range(200) for v in sight(setups, random.Random(seed)).shift]
    assert math.sqrt(sum(v * v for v in shifts) / len(shifts)) == pytest.approx(1.3, abs=0.2)


def test_by_default_the_sim_sees_bricks_exactly_as_main_did_and_names_them():
    import random
    from dataclasses import replace

    from robot_loop.adapters.isaac.body import SimBody
    from robot_loop.domain.model import Block
    from robot_loop.domain.stack import ON_SPOT_MM

    bricks = {
        "khaki_tall_2x4_1": Block("khaki", "khaki_tall_2x4", -325.0, 333.0, 0.0, 76.8),
        "khaki_tall_2x4_2": Block("khaki", "khaki_tall_2x4", -325.4, 333.2, 0.5, 153.6),
        "yellow_2x4_1": Block("yellow", "yellow_2x4", -54.0, 333.0, 90.0, 38.4),
        "yellow_2x4_2": Block("yellow", "yellow_2x4", -120.0, 480.0, -30.0, 38.4),
    }
    body = SimBody.__new__(SimBody)
    body.truth_of = bricks.__getitem__
    body.on_table, body.held, body.lip = tuple(sorted(bricks)), None, np.array([-325.0, 333.0, -100.0])
    body.camera_error, body.noise_mm, body.sight, body.rng = (5.32, 7.41), 1.5, None, random.Random(7)

    rng = random.Random(7)  # SimBody.look on main, before the camera model
    ex, ey = body.camera_error
    want = [
        replace(b, x=round(b.x + ex + rng.gauss(0, 1.5), 2), y=round(b.y + ey + rng.gauss(0, 1.5), 2))
        for n, b in bricks.items()
        if not any(o.top > b.top and math.dist((o.x, o.y), (b.x, b.y)) <= ON_SPOT_MM for m, o in bricks.items() if m != n)
    ]
    got = body.look()
    assert [replace(b, name="") for b in got] == want
    assert [b.name for b in got] == ["khaki_tall_2x4_2", "yellow_2x4_1", "yellow_2x4_2"]


@pytest.mark.parametrize(("off", "press", "lifts"), [(0.0, 10.0, True), (15.0, 10.0, False), (0.0, 5.0, False)])
def test_a_replayed_step_reports_the_grip_the_lift_and_where_the_brick_ended_up(off, press, lifts):
    import random

    from robot_loop.application.replay import replay
    from robot_loop.cmd.replay import DryBody
    from robot_loop.domain.replay import Step, cup_target

    body = DryBody(random.Random(3))
    start, put = cup_target((-200.0, 400.0), 0.0, body.cup), cup_target((-100.0, 450.0), 30.0, body.cup)
    grip = (start[0] + off, start[1])
    moves = ((*grip, 38.4 - press, 1, 0.0), (*grip, 90.0, 1, 0.0), (*put, 28.4, 2, 30.0), (120.0, 440.0, 300.0, 0, 0.0))
    step = Step("s", "yellow_2x4_1", (("yellow_2x4_1", *start, 0.0),), moves, (-200.0, 400.0, 0.0), None, (), True, None)
    r = replay(body, step, body.set_scene, body.truth_of, body.cup_tip_mm)
    assert r["answers"] == ["arrived"] * 4 and r["lifted"] is lifts
    assert math.dist(r["cup"], grip) < 3.0
    assert math.dist(r["after"], put if lifts else start) < 3.0 and math.dist(r["seen"], r["after"]) < 15.0


@pytest.mark.parametrize(
    ("press", "default", "calibrated"),
    [(-2.0, True, False), (0.0, True, False), (5.0, True, False), (6.0, True, True), (10.0, True, True),
     (36.0, False, False)],
)
def test_the_calibrated_cup_lifts_only_pressed_6_mm_into_the_top_and_the_default_is_unchanged(press, default, calibrated):
    lip = (-200, 300, TOP - press)
    assert grips(lip, (-200, 300, 30), 0, TOP, YELLOW, 0.0) is default
    assert grips(lip, (-200, 300, 30), 0, TOP, YELLOW, 0.0, touch.CALIBRATED_MIN_PRESS_MM) is calibrated


def test_only_the_calibrated_camera_model_sees_with_the_replays_look_noise():
    import random

    from robot_loop.adapters.isaac.body import look_noise_mm, sight
    from robot_loop.domain import camera

    setups = {c: camera.from_dict(json.loads((ROOT / f"calibration/cameras/{c}.json").read_text())) for c in ("cam_a", "cam_b")}
    assert sight(setups, random.Random(1)).noise_mm == 1.0
    assert look_noise_mm() == 1.5


@pytest.mark.parametrize("calibrated", [False, True])
@pytest.mark.parametrize("name", sorted(KINDS))
def test_a_sim_attempt_plans_a_press_its_cup_lifts_a_centred_brick_with(calibrated, name):
    import random
    from types import SimpleNamespace

    from robot_loop.adapters.isaac.body import SimBody
    from robot_loop.adapters.kit import cameras
    from robot_loop.application.attempt import grip_press_of, planned
    from robot_loop.domain.model import Block, Target
    from robot_loop.domain.moves import CUP_GRIP, GRIP_PRESS_MM
    from robot_loop.domain.policy import Policy

    body = SimBody.__new__(SimBody)
    body.sim = SimpleNamespace(setups={c.name: c for c in cameras(ROOT / "calibration/cameras")})
    body.min_press_mm = 0.0
    if calibrated:
        body.calibrate(random.Random(1))
    k = KINDS[name]
    block = Block(k.colour, name.rsplit("_", 1)[0], -200.0, 400.0, 0.0, k.height)
    _, moves = planned(Policy(version=0), block, Target(-100.0, 450.0), 0.0, random.Random(1), grip_press=grip_press_of(body))
    x, y, height, _, _ = next(m for m in moves if m[3] == CUP_GRIP)
    assert grips((x, y, height), (block.x, block.y, 0.0), 0.0, block.top, k, 0.0, body.min_press_mm)
    assert grip_press_of(body) == (12.0 if calibrated else GRIP_PRESS_MM)
