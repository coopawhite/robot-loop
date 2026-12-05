import io
import json
import math
import tarfile
from itertools import pairwise
from pathlib import Path

import numpy as np
import pytest

from robot_loop.adapters.antioch import extract, keep_rows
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


def test_suction_needs_the_lip_within_the_cup_room_on_a_flat_top():
    top = 60.0
    assert grips((-200, 300, top - 5), (-200, 306, 30), top, 7.0, 0.0)
    assert not grips((-200, 300, top - 5), (-200, 308, 30), top, 7.0, 0.0)
    assert not grips((-200, 300, top - 5), (-200, 300, 30), top, 7.0, 20.0)
    assert not grips((-200, 300, top + 10), (-200, 300, 30), top, 7.0, 0.0)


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


def test_sim_camera_error_is_as_large_as_the_measured_marker_to_cup_bias():
    import random

    from robot_loop.adapters.isaac.body import camera_error

    sizes = [math.hypot(*camera_error(random.Random(seed))) for seed in range(200)]
    assert 7.6 <= min(sizes) and max(sizes) <= 12.2 and max(sizes) - min(sizes) > 3
