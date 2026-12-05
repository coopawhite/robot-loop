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
    ("min_press", "press", "lifts"), [(0.0, -1.0, True), (0.0, 5.0, True), (6.0, 5.0, False), (6.0, 6.0, True), (3.0, 5.0, True)]
)
def test_suction_needs_the_lip_pressed_at_least_the_kinds_minimum_below_the_top(min_press, press, lifts):
    k = replace(YELLOW, min_press=min_press)
    assert grips((-200, 300, TOP - press), (-200, 300, 30), 0, TOP, k, 0.0) is lifts


@pytest.mark.parametrize(("mode", "writes"), [("nominal", 0), ("random", 4)])
def test_physics_is_random_by_default_and_nominal_leaves_the_stage_and_grips_as_built(monkeypatch, mode, writes):
    import inspect
    from types import SimpleNamespace

    import sim.lrmate
    import sim.rl
    from robot_loop.adapters.isaac import body as isaac_body
    from robot_loop.domain.physics import draw, min_press

    for scenario in (sim.lrmate.lrmate_batch, sim.rl.rl_stack_eval):
        assert inspect.signature(scenario).parameters["physics"].default == "random"
    calls = []
    monkeypatch.setattr(isaac_body.cell, "set_brick_physics", lambda *a: calls.append(a))
    cell = SimpleNamespace(kinds=KINDS, block_prims={n: n for n in KINDS})
    drawn = draw(mode, 7, KINDS)
    isaac_body.SimCell.set_physics(cell, drawn)
    body = isaac_body.SimBody.__new__(isaac_body.SimBody)
    body.sim, body.presses = cell, []
    body._draw_press()
    body._draw_press()
    assert len(calls) == writes
    if drawn is None:
        assert cell.kinds is KINDS and body.presses == []
    else:
        assert {c[0]: c[1:] for c in calls} == {
            n: (drawn.mass_g[n] / 1000, drawn.static_friction, drawn.dynamic_friction) for n in KINDS
        }
        assert body.presses == [min_press(drawn, 0), min_press(drawn, 1)]
        assert {k.min_press for k in cell.kinds.values()} == {body.presses[-1]}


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


@pytest.mark.parametrize("full_size", [True, False])
def test_sim_thumbnails_come_from_the_last_two_renders_and_1080p_files_only_when_asked(tmp_path, full_size):
    from types import SimpleNamespace

    from PIL import Image

    from robot_loop.adapters.isaac.body import SimBody

    renders = iter([{c: np.full((1080, 1920, 3), v, np.uint8) for c in ("cam_a", "cam_b")} for v in (10, 120, 240)])
    body = SimBody.__new__(SimBody)
    body.sim = SimpleNamespace(render=lambda: next(renders))
    body.out, body.full_size, body.shots, body.frames = tmp_path, full_size, [], []
    for _ in range(3):
        body.snapshot()
    images = body.images()
    assert sorted(images) == ["after-cam_a.jpg", "after-cam_b.jpg", "before-cam_a.jpg", "before-cam_b.jpg"]
    before, after = (Image.open(io.BytesIO(images[f"{w}-cam_a.jpg"])) for w in ("before", "after"))
    assert before.size == (640, 360) and abs(before.getpixel((0, 0))[0] - 120) < 3 and after.getpixel((0, 0))[0] > 235
    assert len(list(tmp_path.glob("*.jpg"))) == (6 if full_size else 0)


def test_sim_camera_error_is_as_large_as_the_measured_marker_to_cup_bias():
    import random

    from robot_loop.adapters.isaac.body import camera_error

    sizes = [math.hypot(*camera_error(random.Random(seed))) for seed in range(200)]
    assert 7.6 <= min(sizes) and max(sizes) <= 12.2 and max(sizes) - min(sizes) > 3


def test_the_real_camera_draws_around_the_real_arms_measured_bias_with_its_look_noise():
    import random
    import statistics

    from robot_loop.adapters.isaac.body import NOISE_MODEL, real_camera

    real = json.loads(NOISE_MODEL.read_text())["real_arm"]
    draws = [real_camera(random.Random(seed)) for seed in range(400)]
    for i, axis in enumerate(("x", "y")):
        errors = [error[i] for error, _ in draws]
        assert abs(statistics.fmean(errors) - real["camera_bias_mm"][axis]) < 0.3
        assert abs(statistics.stdev(errors) - real["camera_bias_sigma_mm"][axis]) < 0.25
    assert {noise for _, noise in draws} == {(real["look_noise_sigma_mm"]["x"], real["look_noise_sigma_mm"]["y"])}
