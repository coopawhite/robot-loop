import json
import math
import random
import re
import socket
import subprocess
import sys
import time
import urllib.request
from dataclasses import replace
from pathlib import Path
from statistics import fmean

import cv2
import numpy as np
import pytest

from robot_loop.adapters import block_file, local
from robot_loop.adapters.local import Folder
from robot_loop.adapters.robot import calibration, cameras, vision
from robot_loop.adapters.robot.body import Camera, RobotBody, to_jpeg
from robot_loop.adapters.robot.calibration import Calibration, Limits
from robot_loop.application import robot_run
from robot_loop.application.attempt import CameraLost
from robot_loop.application.publish import publish_or_keep
from robot_loop.cmd.run_robot import source_for
from robot_loop.domain import camera, stack
from robot_loop.domain.bundle import Telemetry
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.perception import Noise
from robot_loop.domain.policy import Policy
from robot_loop.ports import NoSheet

ROOT = Path(__file__).resolve().parents[1]
SHEET_PNG = ROOT / "vendor/lr_mate_starter/markers/target_sheet_A3_420x297mm.png"
FAKE = ROOT / "vendor/lr_mate_starter/python/fake_robot.py"
CAL = calibration.load(ROOT / "calibration/fake.json")

PX_PER_MM = 4
TABLE_MM = (800, 500)
SHEET_AT_MM = (140, 100)  # where the sheet's top-left corner sits on the table image
COLOURS = {
    "red": (0, 0, 255),
    "orange": (0, 140, 255),
    "green": (0, 200, 0),
    "blue": (255, 0, 0),
    "purple": (170, 40, 130),
}


def table_px(x: float, y: float) -> tuple[float, float]:
    """A sheet-frame point (x right, y up, mm) as a pixel of the table image."""
    return ((SHEET_AT_MM[0] + x) * PX_PER_MM, (SHEET_AT_MM[1] + 297 - y) * PX_PER_MM)


def table_image(
    blocks: list[tuple[str, float, float, float, float, float]],
) -> np.ndarray:
    """The sheet on a white table with coloured rectangles (colour, x, y, long, short, angle) drawn flat on it."""
    img = np.full((TABLE_MM[1] * PX_PER_MM, TABLE_MM[0] * PX_PER_MM, 3), 255, np.uint8)
    sheet = cv2.resize(
        cv2.imread(str(SHEET_PNG)),
        None,
        fx=PX_PER_MM / 10,
        fy=PX_PER_MM / 10,
        interpolation=cv2.INTER_AREA,
    )
    x0, y0 = (round(v * PX_PER_MM) for v in SHEET_AT_MM)
    img[y0 : y0 + sheet.shape[0], x0 : x0 + sheet.shape[1]] = sheet
    for colour, x, y, long, short, angle in blocks:
        a = math.radians(angle)
        corners = []
        for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            du, dv = u * long / 2, v * short / 2
            corners.append(
                table_px(
                    x + du * math.cos(a) - dv * math.sin(a),
                    y + du * math.sin(a) + dv * math.cos(a),
                )
            )
        cv2.fillPoly(img, [np.round(corners).astype(np.int32)], COLOURS[colour])
    return img


def camera_view(table: np.ndarray, corners) -> np.ndarray:
    w, h = table.shape[1], table.shape[0]
    h_cam = cv2.getPerspectiveTransform(
        np.float32([[0, 0], [w, 0], [w, h], [0, h]]), np.float32(corners)
    )
    return cv2.warpPerspective(table, h_cam, (1920, 1080), borderValue=(255, 255, 255))


VIEW_A = [(100, 60), (1800, 100), (1880, 1030), (40, 980)]
VIEW_B = [(60, 120), (1850, 40), (1790, 1040), (130, 940)]
SCENE = [
    ("red", 470, 40, 60, 60, 10),
    ("blue", 520, 170, 128, 64, 30),
    ("orange", 470, 260, 96, 64, -20),
]


def test_sheet_layout_matches_the_marker_image():
    found = vision.detect_markers(cv2.imread(str(SHEET_PNG)))
    assert sorted(found) == list(range(24))
    for i, px in found.items():
        mm = np.column_stack([px[:, 0] / 10, 297 - px[:, 1] / 10])
        assert np.abs(mm - vision.marker_corners(i)).max() < 0.3


def sees_one_cube(frames):
    x, y = CAL.to_world(470, 40)
    return [Block("red", "cube", x, y, 10.0, 60.0)]


def test_sheet_points_map_to_world_by_rotation_then_offset():
    cal = Calibration((100.0, 200.0), 90.0, CAL.limits, ())
    x, y = cal.to_world(10.0, 0.0)
    assert (round(x, 6), round(y, 6)) == (100.0, 210.0)


def test_limits_box_is_inclusive():
    box = Limits((0, 10), (0, 10), (0, 10), (-90, 90))
    assert box.allows(0, 10, 5, 90)
    assert not box.allows(10.1, 5, 5, 0)
    assert not box.allows(5, 5, 5, 91)


def test_snapshots_are_640_pixels_wide_jpegs():
    jpeg = to_jpeg(np.zeros((1080, 1920, 3), np.uint8))
    assert cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR).shape[:2] == (
        360,
        640,
    )


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def controller():
    port = free_port()
    proc = subprocess.Popen(
        [sys.executable, str(FAKE), "--port", str(port), "--speed", "200"],
        stdout=subprocess.DEVNULL,
    )
    for _ in range(100):
        try:
            urllib.request.urlopen(f"http://127.0.0.1:{port}/MD/NUMREG.VA", timeout=1)
            break
        except OSError:
            time.sleep(0.05)
    yield f"127.0.0.1:{port}"
    proc.terminate()
    proc.wait()


@pytest.fixture
def scene_png(tmp_path):
    path = tmp_path / "scene.png"
    cv2.imwrite(str(path), camera_view(table_image(SCENE[:1]), VIEW_A))
    return str(path)


def test_a_move_outside_the_box_is_refused_before_any_request(tmp_path):
    body = RobotBody("127.0.0.1:9", CAL, [], tmp_path)  # nothing listens on port 9
    assert body.move(999, 300, 50, 0, 0) == "rejected:limits"
    assert body.move(-175, 300, 600, 0, 0) == "rejected:limits"


def test_the_body_moves_the_pretend_arm_and_saves_pictures(
    controller, scene_png, tmp_path
):
    body = RobotBody(controller, CAL, [Camera(scene_png), Camera(scene_png)], tmp_path, vision=sees_one_cube)
    assert body.ready() == ""
    assert body.move(-175, 300, 100, 0, 0) == "arrived"
    assert body.ready() == ""
    assert body.look()[0].colour == "red"
    first = body.snapshot()
    assert Path(first).name.endswith("-cam_a.jpg")
    assert {p.name.split("-")[-1] for p in body.shots[0].values()} == {
        "cam_a.jpg",
        "cam_b.jpg",
    }


def test_an_unreachable_target_times_out_and_the_body_reports_what_to_fix(
    controller, tmp_path
):
    wide = Calibration(
        CAL.offset, 0.0, Limits((-600, 600), (0, 800), (0, 300)), CAL.targets
    )
    body = RobotBody(controller, wide, [], tmp_path, timeout_s=1.0)
    assert body.move(-505, 695, 300, 0, 0) == "timeout"
    assert "TOUCH2 is not running" in body.ready()


def scripted(answers):
    queue = list(answers)
    return lambda prompt: queue.pop(0)


def test_planned_moves_are_the_moves_attempted(controller, scene_png, tmp_path):
    rng = random.Random(3)
    body = RobotBody(controller, CAL, [Camera(scene_png)], tmp_path / "pictures", vision=sees_one_cube)
    block = body.look()[0]
    target = CAL.targets[0]
    policy = Policy(version=0)
    c, moves = robot_run.planned(policy, block, target, 10.0, rng)
    ep = robot_run.attempt(body, policy, block, target, "fake", 10.0, rng)
    assert ep.correction == c
    assert {"x", "y", "z"} <= set(next(m for m in ep.moves if m["to"][3] == 1)["state"]["tool"])
    assert ep.seen and ep.seen[0]["colour"] == "red"
    assert [tuple(m["to"]) for m in ep.moves] == [
        tuple(round(v, 2) for v in m) for m in moves
    ]


def test_an_approved_attempt_is_confirmed_and_published(
    controller, scene_png, tmp_path
):
    out = tmp_path / "runs"
    body = RobotBody(controller, CAL, [Camera(scene_png)], out / "images", vision=sees_one_cube)
    sink = Folder(out / "telemetry")
    said = []
    answers = ["yes", "placed cup_offset the cup slipped", "s", "q"]
    done = robot_run.run(
        body,
        Policy(version=0),
        CAL.targets,
        3,
        0.0,
        "fake",
        random.Random(1),
        lambda ep: local.append_rows(out / "rows.jsonl", [ep]),
        None,
        sink,
        ask=scripted(answers),
        say=said.append,
    )
    assert len(done) == 1
    ep = done[0]
    assert (ep.outcome, ep.cause, ep.labelled_by, ep.note) == (
        "placed",
        "cup_offset",
        "operator",
        "the cup slipped",
    )
    assert ep.source == "fake"
    assert ep.before_image == "images/before-cam_a.jpg" and ep.after_image == "images/after-cam_a.jpg"
    manifests = list((out / "telemetry").rglob("manifest.json"))
    assert len(manifests) == 1
    manifest = json.loads(manifests[0].read_text())
    assert [Path(p).name for p in manifest["images"]] == [
        "after-cam_a.jpg",
        "before-cam_a.jpg",
    ]
    assert local.read_rows(out)[0].id == ep.id
    assert any("Judged" in line for line in said)


def test_without_yes_the_arm_does_not_move(controller, scene_png, tmp_path):
    body = RobotBody(controller, CAL, [Camera(scene_png)], tmp_path / "pictures", vision=sees_one_cube)
    before = body.bot.read_regs()
    done = robot_run.run(
        body,
        Policy(version=0),
        CAL.targets,
        2,
        0.0,
        "fake",
        random.Random(1),
        lambda ep: None,
        None,
        Folder(tmp_path / "t"),
        ask=scripted(["no", "s"]),
        say=lambda s: None,
    )
    assert done == [] and body.bot.read_regs() == before


def test_a_plan_outside_the_box_is_skipped_without_asking(
    controller, scene_png, tmp_path
):
    tight = Calibration(CAL.offset, 0.0, Limits((0, 1), (0, 1), (0, 1)), CAL.targets)
    body = RobotBody(controller, tight, [Camera(scene_png)], tmp_path / "pictures", vision=sees_one_cube)
    said = []
    done = robot_run.run(
        body,
        Policy(version=0),
        CAL.targets,
        1,
        0.0,
        "fake",
        random.Random(1),
        lambda ep: None,
        None,
        Folder(tmp_path / "t"),
        ask=scripted([]),
        say=said.append,
    )
    assert done == [] and any("outside the limit box" in s for s in said)


class FailingSink:
    def put(self, key, body, content_type):
        raise OSError("network down")


def test_a_failed_upload_falls_back_to_the_local_sink(tmp_path):
    ep = Episode(
        "e1",
        "robot",
        0,
        "2026-12-05T01:00:00+00:00",
        Block("red", "cube", 0, 0, 0, 60),
        Target(1, 1),
        Correction(),
        "placed",
    )
    local = Folder(tmp_path)
    prefix = publish_or_keep(Telemetry(ep), FailingSink(), local, lambda s: None)
    assert (tmp_path / prefix / "manifest.json").exists()


def test_the_operator_can_relabel_or_accept():
    ep = Episode(
        "e1",
        "robot",
        0,
        "t",
        Block("red", "cube", 0, 0, 0, 60),
        Target(1, 1),
        Correction(),
        "not_lifted",
        labelled_by="judge",
    )
    assert robot_run.parse_verdict("", ep) is ep
    assert robot_run.parse_verdict("exploded", ep) is None
    relabelled = robot_run.parse_verdict(
        "dropped drop_in_carry fell near the target", ep
    )
    assert (relabelled.outcome, relabelled.cause, relabelled.note) == (
        "dropped",
        "drop_in_carry",
        "fell near the target",
    )


def test_fake_controller_attempts_are_never_published_as_robot():
    assert source_for("127.0.0.1:8080") == "fake"
    assert source_for("localhost:8080") == "fake"
    assert source_for("10.0.0.5") == "robot"


def test_the_next_target_is_clear_of_the_block():
    block = Block("red", "cube", CAL.targets[0].x, CAL.targets[0].y, 0.0, 60.0)
    for seed in range(20):
        t = robot_run.next_target(block, CAL.targets, random.Random(seed))
        assert ((t.x - block.x) ** 2 + (t.y - block.y) ** 2) ** 0.5 >= 60


def test_an_unattended_run_needs_one_start_and_publishes_every_attempt(controller, scene_png, tmp_path):
    out = tmp_path / "runs"
    body = RobotBody(controller, CAL, [Camera(scene_png)], out / "images", vision=sees_one_cube)
    done = robot_run.run_auto(
        body, Policy(version=0), CAL.targets, 3, 0.0, "fake", random.Random(1), lambda ep: None, None,
        Folder(out / "telemetry"), ask=scripted([""]), say=lambda s: None, batch_id="b1",
    )
    assert len(done) == 3
    assert {(ep.labelled_by, ep.batch_id) for ep in done} == {("judge", "b1")}
    assert len(list((out / "telemetry").rglob("manifest.json"))) == 3


class EmptyTable:
    limits = CAL.limits

    def ready(self):
        return ""

    def look(self):
        return []


def test_an_unattended_run_pauses_for_a_reset_when_no_block_is_seen(tmp_path):
    said = []
    done = robot_run.run_auto(
        EmptyTable(), Policy(version=0), CAL.targets, 3, 0.0, "fake", random.Random(1), lambda ep: None, None,
        Folder(tmp_path), ask=scripted(["", "q"]), say=said.append,
    )
    assert done == [] and any("no block is in view" in line for line in said)


def test_a_stop_ends_an_unattended_run(tmp_path):
    done = robot_run.run_auto(
        EmptyTable(), Policy(version=0), CAL.targets, 3, 0.0, "fake", random.Random(1), lambda ep: None, None,
        Folder(tmp_path), ask=scripted([""]), say=lambda s: None, stopped=lambda: True,
    )
    assert done == []


def sheet_seen_by(setup, cal=CAL) -> np.ndarray:
    """The table image as the pinhole camera in setup sees it, with the sheet lying at the plate's height."""
    table = table_image([])
    h, w = table.shape[:2]
    corners = [(0, 0), (w, 0), (w, h), (0, h)]
    sheet_mm = [
        (u / PX_PER_MM - SHEET_AT_MM[0], 297 - (v / PX_PER_MM - SHEET_AT_MM[1]))
        for u, v in corners
    ]
    world = np.array([(*cal.to_world(x, y), cal.plate_z) for x, y in sheet_mm])
    right, down, forward = camera.axes(setup.pose)
    r = np.array([right, down, forward])
    tvec = -r @ np.array(setup.pose.position)
    px, _ = cv2.projectPoints(
        world, cv2.Rodrigues(r)[0], tvec, cameras.lens_matrix(setup.intrinsics), None
    )
    to_cam = cv2.getPerspectiveTransform(
        np.float32(corners), np.float32(px.reshape(-1, 2))
    )
    return cv2.warpPerspective(
        table, to_cam, (setup.width, setup.height), borderValue=(255, 255, 255)
    )


SHEET_CENTRE = (-210.0, 298.5, -325.0)


@pytest.mark.parametrize(
    "pose",
    [
        camera.Pose((80.0, 670.0, 570.0), SHEET_CENTRE, 0.0),
        camera.Pose((-500.0, 600.0, 450.0), SHEET_CENTRE, 4.0),
    ],
)
def test_pose_fit_finds_the_camera_from_the_sheet(pose):
    truth = camera.c920("cam_a", 0, pose)
    start = replace(truth, pose=camera.Pose((0.0, 0.0, 0.0), (0.0, 0.0, -1.0)))
    fitted, error_px = cameras.fit_pose(sheet_seen_by(truth), start, CAL)
    assert error_px < 1.0
    assert math.dist(fitted.pose.position, pose.position) < 3.0
    assert math.dist(fitted.pose.look_at, pose.look_at) < 3.0
    assert abs(fitted.pose.roll_deg - pose.roll_deg) < 0.3


def test_lens_fit_finds_the_focal_length_from_tilted_sheets():
    lens = camera.Intrinsics(1500.0, 1500.0, 940.0, 550.0)
    views = [
        replace(
            camera.c920("cam_a", 0, camera.Pose(eye, SHEET_CENTRE, roll)),
            intrinsics=lens,
        )
        for eye, roll in [
            ((-210.0, -100.0, 50.0), 0.0),
            ((250.0, 300.0, 0.0), 10.0),
            ((-700.0, 400.0, 30.0), -8.0),
            ((-210.0, 750.0, 40.0), 5.0),
            ((100.0, 0.0, 100.0), -15.0),
            ((-210.0, 298.0, 300.0), 30.0),
        ]
    ]
    fitted, rms = cameras.fit_lens(
        [sheet_seen_by(v) for v in views], camera.c920("cam_a", 0, views[0].pose)
    )
    assert rms < 1.0
    assert abs(fitted.intrinsics.fx - 1500.0) < 15.0
    assert abs(fitted.intrinsics.cx - 940.0) < 15.0


def test_camera_file_round_trips(tmp_path):
    setup = camera.c920(
        "cam_b", 1, camera.Pose((-430.0, 670.0, 570.0), (-175.0, 450.0, -330.0), 2.5)
    )
    cameras.save(setup, tmp_path / "cam_b.json")
    assert cameras.load(tmp_path / "cam_b.json") == replace(
        setup,
        intrinsics=replace(
            setup.intrinsics,
            fx=round(setup.intrinsics.fx, 2),
            fy=round(setup.intrinsics.fy, 2),
        ),
    )


def test_block_file_reads_each_block_by_name(tmp_path):
    entry = {
        "name": "khaki_2x4", "colour": "khaki", "footprint_mm": [64.0, 32.0], "height_mm": 19.2,
        "stud_height_mm": 1.7, "stud_diameter_mm": 4.8, "mass_g": 12.0, "cup_room_mm": 8.0,
        "model": "khaki_2x4.step", "mesh": "khaki_2x4.usd",
    }
    (tmp_path / "blocks.json").write_text(json.dumps({"blocks": [entry]}))
    kind = block_file.load(tmp_path / "blocks.json")["khaki_2x4"]
    assert (kind.footprint, kind.height, kind.cup_room, kind.mesh) == ((64.0, 32.0), 19.2, 8.0, "khaki_2x4.usd")


def test_every_block_names_a_cad_model_and_mesh_that_exist():
    for kind in block_file.load().values():
        assert (ROOT / kind.model).is_file() and (ROOT / kind.mesh).is_file(), kind.name


def test_the_fake_arm_builds_and_takes_down_the_tower_with_version_0(controller):
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World
    from robot_loop.application.stack_run import run_cycles
    from robot_loop.domain import stack

    rng = random.Random(2)
    body = FakeBody(World(blocks=[], rng=rng), controller)
    tower = stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load())
    body.scatter(tower.free, rng)
    published = []
    eps = run_cycles(body, Policy(version=0), tower, 2, "fake", published.append, rng, lambda _: False, say=lambda _: None)
    assert [(ep.task, ep.level, ep.outcome) for ep in eps] == 2 * (
        [("stack", lvl, "placed") for lvl in range(4)] + [("unstack", lvl, "placed") for lvl in (3, 2, 1, 0)]
    )
    assert len(published) == 16 and stack.stack_rate(eps, 4) == 1.0
    assert all(CAL.limits.allows(*m["to"][:3], m["to"][4]) for ep in eps for m in ep.moves)


class FakeArm:
    """The fake body with the limit box and readiness check that runs on an arm need."""

    def __init__(self, controller, limits=CAL.limits, problem=""):
        from robot_loop.adapters.fake.body import FakeBody
        from robot_loop.adapters.fake.world import World

        self.body, self.limits, self.problem = FakeBody(World(blocks=[], rng=random.Random(2)), controller), limits, problem
        self.sent = []

    def __getattr__(self, name):
        return getattr(self.body, name)

    def move(self, *to):
        self.sent.append(to)
        return self.body.move(*to)

    def ready(self):
        return self.problem


def tower():
    from robot_loop.domain import stack

    return stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load())


@pytest.mark.parametrize(
    ("offset", "home"),
    [(0.0, True), (1.0, True), (3.0, True), (4.75, True), (6.0, False), (8.0, False)],
)
def test_the_pretend_table_seats_a_brick_within_the_stud_capture(offset, home):
    from robot_loop.adapters.fake.world import World
    from robot_loop.domain.model import Block

    world = World(blocks=[])
    kind = world.kinds["yellow_2x4"]
    lower = Block(kind.colour, "yellow_2x4", -175.0, 520.0, 0.0, kind.height)
    world.blocks = [lower]
    landed = world.rest(replace(lower, x=lower.x + offset, top=0.0))
    if home:
        assert (landed.x, landed.y) == (lower.x, lower.y)
        assert landed.top == pytest.approx(lower.top + kind.height)
    else:
        assert landed.x == pytest.approx(lower.x + offset)
        assert landed.top == pytest.approx(lower.top + kind.stud_height + kind.height)
        assert landed.top - (lower.top + kind.height) > 5


def test_an_attended_stack_run_asks_before_each_step_and_builds_the_tower(controller, tmp_path):
    arm = FakeArm(controller)
    arm.scatter(CAL.targets, random.Random(2))
    asked = []

    def ask(prompt):
        asked.append(prompt)
        return "yes" if "yes" in prompt else ""

    done = robot_run.run_stack(
        arm, Policy(version=0), tower(), "stack", (), 0.0, "fake", random.Random(1), lambda ep: None, None,
        Folder(tmp_path), ask=ask, say=lambda s: None,
    )
    assert [(ep.level, ep.outcome, ep.labelled_by) for ep in done] == [(lvl, "placed", "judge") for lvl in range(4)]
    assert sum("yes" in p for p in asked) == 4
    assert len(list(tmp_path.rglob("manifest.json"))) == 4


def test_a_stack_step_outside_the_box_stops_the_run_before_the_arm_moves(controller, tmp_path):
    from robot_loop.adapters.robot.calibration import Limits

    low = Limits(CAL.limits.x, CAL.limits.y, (0, 100), CAL.limits.angle)
    arm = FakeArm(controller, low)
    arm.scatter(CAL.targets, random.Random(2))
    said = []
    done = robot_run.run_stack(
        arm, Policy(version=0), tower(), "stack", (), 0.0, "fake", random.Random(1), lambda ep: None, None,
        Folder(tmp_path), ask=scripted([""]), say=said.append,
    )
    assert done == [] and any("outside the limit box" in line for line in said)


def test_unattended_stack_cycles_publish_every_step(controller, tmp_path):
    arm = FakeArm(controller)
    arm.scatter(CAL.targets, random.Random(2))
    done = robot_run.run_stack_auto(
        arm, Policy(version=0), tower(), 1, 0.0, "fake", random.Random(1), lambda ep: None, None,
        Folder(tmp_path), ask=scripted([""]), say=lambda s: None,
    )
    assert [ep.task for ep in done] == ["stack"] * 4 + ["unstack"] * 4
    assert all(ep.reward for ep in done)


def test_unattended_stack_cycles_send_no_move_while_the_arm_is_not_ready(controller, tmp_path):
    arm = FakeArm(controller, problem="TOUCH is stopped")
    arm.scatter(CAL.targets, random.Random(2))
    said = []
    done = robot_run.run_stack_auto(
        arm, Policy(version=0), tower(), 1, 0.0, "fake", random.Random(1), lambda ep: None, None,
        Folder(tmp_path), ask=scripted(["", "q"]), say=said.append,
    )
    assert (done, arm.sent) == ([], [])
    assert any("TOUCH is stopped" in line for line in said)


def test_a_stack_batch_records_the_truth_and_stops_when_cancelled(controller):
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World
    from robot_loop.application.stack_run import run_cycles
    from robot_loop.domain import stack

    rng = random.Random(2)
    body = FakeBody(World(blocks=[], rng=rng), controller)
    tower = stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load())
    body.scatter(tower.free, rng)
    published, calls = [], []

    def cancelled():
        calls.append(1)
        if len(calls) > 3:
            raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        run_cycles(body, Policy(version=0), tower, 1, "fake", published.append, rng, lambda _: False,
                   say=lambda _: None, cancelled=cancelled, truth=lambda: {"n": len(calls)})
    assert [t.episode.truth for t in published] == [{"n": 1}, {"n": 2}, {"n": 3}]


@pytest.mark.parametrize("ignored", [11, 12, 13, 14, 15])
def test_a_move_whose_register_write_the_controller_ignores_is_rejected_before_the_arm_moves(ignored):
    import importlib.util

    from robot_client import Robot

    spec = importlib.util.spec_from_file_location("fake_robot", FAKE)
    fake = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fake)

    class Ignoring(fake.Handler):
        def do_GET(self):
            if "comset" in self.path.lower() and f"sIndx={ignored}&" in self.path:
                return self._send("ComSet done")
            return super().do_GET()

    fake.Handler = Ignoring
    port = free_port()
    srv = fake.serve(port, speed=200)
    try:
        bot = Robot(f"127.0.0.1:{port}")
        start = bot.position()
        assert bot.move_to(-175.0, 400.0, 120.0, cup=1, angle=30.0) == f"rejected:readback R{ignored}"
        assert bot.get_reg(10) == 0 and bot.position() == start
    finally:
        srv.shutdown()


def test_a_stack_run_parks_the_empty_cup_before_every_look(controller):
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World
    from robot_loop.application.stack_run import stack_run
    from robot_loop.domain import stack

    calls = []

    class Recording(FakeBody):
        def move(self, *to):
            calls.append(("move", to[:3]))
            return super().move(*to)

        def look(self):
            calls.append(("look",))
            return super().look()

    rng = random.Random(2)
    body = Recording(World(blocks=[], rng=rng), controller)
    tower = stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load(), CAL.park)
    body.scatter(tower.free, rng)
    steps, placed, why = stack_run(body, Policy(version=0), tower, "stack", (), "fake", lambda t: None, rng, say=lambda _: None)
    assert (placed, why) == (stack.ORDER, "")
    looks = [i for i, c in enumerate(calls) if c == ("look",)]
    after_moves = [i for i in looks if i and calls[i - 1][0] == "move"]
    assert len(after_moves) == len(steps) == 4
    assert all(calls[i - 1][1][:2] == CAL.park[:2] for i in after_moves)


@pytest.mark.parametrize(
    ("rates", "levels"),
    [
        ({"sim": [(0, 1, 10), (1, 4, 10)], "robot": [(1, 1, 4)]},
         {("robot", 1): {0: (2, 4)}, ("sim", 0): {0: (5, 10), 1: (1, 4)}, ("sim", 1): {0: (8, 10), 1: (3, 5), 2: (1, 2)}}),
        ({"sim": [(0, 6, 6), (1, 0, 11)]}, {("sim", 0): {0: (6, 6)}, ("sim", 1): {0: (0, 11)}}),
    ],
)
def test_the_pitch_chart_is_a_png(tmp_path, rates, levels):
    from robot_loop.adapters import chart

    chart.write(tmp_path / "chart.png", rates, levels)
    assert (tmp_path / "chart.png").read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"


class Blind:
    """A body whose cameras give no sheet picture for the first `misses` looks."""

    def __init__(self, misses, error=NoSheet):
        self.misses, self.looks, self.error = misses, 0, error

    def look(self):
        self.looks += 1
        if self.looks <= self.misses:
            raise self.error("cam_b gave no picture of the sheet")
        return []

    def move(self, *_):
        return "arrived"

    def snapshot(self):
        return ""


def steady(body, answers=(), audits=None, auto=True, slept=None):
    return robot_run.Steady(body, scripted(list(answers)), lambda _: None, auto,
                            (slept if slept is not None else []).append, (audits if audits is not None else []).append)


@pytest.mark.parametrize(("misses", "sleeps", "lost"), [(2, [2.0, 2.0], False), (3, [2.0] * 3, False), (4, [2.0] * 3, True)])
def test_an_unattended_look_retries_a_camera_dropout_three_times_2_s_apart(misses, sleeps, lost):
    slept = []
    body = steady(Blind(misses), slept=slept)
    if lost:
        with pytest.raises(CameraLost, match="cam_b"):
            body.look()
    else:
        assert body.look() == []
    assert slept == sleeps


@pytest.mark.parametrize(("answers", "lost"), [(["", ""], False), (["q"], True)])
def test_an_attended_look_waits_for_enter_after_a_camera_dropout(answers, lost):
    body = steady(Blind(2), answers, auto=False)
    if lost:
        with pytest.raises(CameraLost):
            body.look()
    else:
        assert body.look() == []


def test_a_look_that_fails_for_another_reason_is_not_retried():
    with pytest.raises(ValueError):
        steady(Blind(1, ValueError)).look()


def blind_after_moving(controller, fail_move=None):
    arm = FakeArm(controller)
    arm.scatter(CAL.targets, random.Random(2))
    see, go = arm.body.look, arm.move

    def look():
        if arm.sent:
            raise NoSheet("cam_a gave no picture of the sheet")
        return see()

    def move(*to):
        answer = go(*to)
        return "timeout" if len(arm.sent) == fail_move else answer

    arm.look, arm.move = look, move
    return arm


def stack_cycle(body, kept, tmp_path):
    robot_run.run_stack_auto(body, Policy(version=0), tower(), 1, 0.0, "fake", random.Random(1), kept.append, None,
                             Folder(tmp_path), ask=scripted([""]), say=lambda _: None)


def test_a_camera_lost_after_the_moves_keeps_an_unjudged_audit_record_and_no_attempt(controller, tmp_path):
    arm, kept, audits = blind_after_moving(controller), [], []
    with pytest.raises(CameraLost) as lost:
        stack_cycle(steady(arm, audits=audits), kept, tmp_path)
    assert lost.value.moved and kept == [] and not list(tmp_path.rglob("manifest.json"))
    [record] = audits
    assert (record["outcome"], record["camera_error"]) == ("unjudged", "cam_a gave no picture of the sheet")
    assert [tuple(m["to"]) for m in record["moves"]] == [tuple(round(v, 2) for v in m) for m in arm.sent]


def test_a_failed_move_followed_by_a_camera_loss_keeps_the_move_failed_attempt(controller, tmp_path):
    arm, kept, audits = blind_after_moving(controller, fail_move=4), [], []
    with pytest.raises(CameraLost) as lost:
        stack_cycle(steady(arm, audits=audits), kept, tmp_path)
    assert [(ep.outcome, ep.seen, len(ep.moves)) for ep in kept] == [("move_failed", [], 4)]
    assert lost.value.moved and audits == []


def test_a_camera_lost_before_any_move_keeps_no_audit_record():
    audits = []
    with pytest.raises(CameraLost) as lost:
        steady(Blind(9), audits=audits).look()
    assert audits == [] and not lost.value.moved


def test_an_attended_stack_run_names_the_missing_bricks_and_stops_before_moving(controller, tmp_path):
    real = calibration.load(ROOT / "calibration/robot.json")
    shot = ROOT / "tests/fixtures/arm/yellow_1"
    body = RobotBody(controller, real, [Camera(str(shot / "cam_a.jpg")), Camera(str(shot / "cam_b.jpg"))], tmp_path)
    tower = stack.Tower(stack.ORDER, real.stack, real.targets, block_file.load(), real.park,
                        tuple(tuple(map(float, c)) for c in vision.sheet_corners(real)))
    said, start = [], body.bot.position()
    done = robot_run.run_stack(body, Policy(version=0), tower, "stack", (), 0.0, "fake", random.Random(1),
                               lambda ep: None, None, Folder(tmp_path), ask=scripted(["q"]), say=said.append)
    assert done == [] and body.bot.position() == start
    assert "  Missing: khaki_tall_2x4 (saw 0 of 2)" in said and "  Missing: yellow_2x4 (saw 1 of 2)" in said


@pytest.mark.parametrize(("angle", "flange"), [(0.0, (-201.0, 400.0)), (90.0, (-200.0, 399.0))])
def test_the_robot_body_sends_the_flange_that_puts_the_cup_on_the_target(controller, tmp_path, angle, flange):
    body = RobotBody(controller, replace(CAL, cup_offset=(1.0, 0.0)), [], tmp_path)
    assert body.move(-200.0, 400.0, 100.0, 0, angle) == "arrived"
    assert (body.bot.get_reg(11), body.bot.get_reg(12)) == pytest.approx(flange)


def test_the_robot_body_checks_the_limits_on_the_flange_it_sends(controller, tmp_path):
    body = RobotBody(controller, replace(CAL, cup_offset=(-1.0, 0.0)), [], tmp_path)
    assert body.move(CAL.limits.x[1], 400.0, 100.0, 0, 0.0) == "rejected:limits"


@pytest.mark.parametrize(("extra", "press"), [({}, 5.0), ({"grip_press_mm": 12.0}, 12.0)])
def test_the_calibration_gives_the_grip_press_or_the_default(extra, press):
    d = json.loads((ROOT / "calibration/fake.json").read_text())
    assert calibration.from_dict({**d, **extra}).grip_press == press


class Picks:
    """A vision model that names the brick of the wanted kind furthest from the stack spot, or fails."""

    def __init__(self, fail=False):
        self.fail, self.images = fail, []

    def answer(self, prompt, images):
        if self.fail:
            raise OSError("unreachable")
        self.images.append(sorted(images))

        def xy(text):
            return float(text.split("x=")[1].split()[0]), float(text.split("y=")[1].split()[0])

        spot = xy(prompt.split("The tower stands at ")[1])
        placed = prompt.split("Placed so far: ")[1].split(".")[0]
        order = prompt.split("bottom first: ")[1].split(".")[0].split(", ")
        wanted = order[0 if placed == "nothing" else len(placed.split(", "))]
        bricks = [ln for ln in prompt.splitlines() if ln[:1].isdigit() and ln.split(": ")[1].startswith(wanted + " ")]
        far = max(bricks, key=lambda ln: math.dist(xy(ln), spot))
        return json.dumps({"block": int(far.split(":")[0]), "reason": "furthest"})


@pytest.mark.parametrize("fail", [False, True])
def test_a_vla_planned_stack_run_builds_the_tower_and_notes_who_chose_each_step(controller, fail):
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World
    from robot_loop.application.plan import vla_choice
    from robot_loop.application.stack_run import run_cycles

    rng = random.Random(2)
    body = FakeBody(World(blocks=[], rng=rng), controller)
    tower = stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load())
    body.scatter(tower.free, rng)
    model = Picks(fail)
    eps = run_cycles(
        body, Policy(version=0), tower, 1, "fake", lambda t: None, rng, lambda _: False,
        say=lambda _: None, choose=vla_choice(model, "build it", tower, say=lambda _: None),
    )
    stacked = [ep for ep in eps if ep.task == "stack"]
    assert stack.stack_rate(eps, 4) == 1.0
    assert all(ep.note.startswith("planner rule" if fail else "planner vla") for ep in stacked)
    assert all(ep.note == "" for ep in eps if ep.task == "unstack")
    assert fail or all(name.startswith("after-") for names in model.images for name in names)


OFF = Policy(version=0, default=Correction(dx=40.0, dy=40.0))


def prepared_fake(controller):
    """The pretend arm, and a `prepare` that records each cycle's seed with the first look after it."""
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World

    starts = []

    class FirstLook(FakeBody):
        fresh = False

        def look(self):
            seen = super().look()
            if self.fresh:
                starts[-1].append(seen)
                self.fresh = False
            return seen

    body = FirstLook(World(blocks=[]), controller)
    tower = stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load())

    def prepare(s):
        body.world.rng = random.Random(s)
        body.scatter(tower.free, random.Random(s))
        body.fresh = True
        starts.append([s])

    return body, tower, prepare, starts


@pytest.mark.parametrize(("current", "candidate", "promoted"), [(OFF, Policy(version=1), True), (Policy(version=0), replace(OFF, version=1), False)])
def test_an_improve_round_keeps_a_candidate_only_when_it_beats_the_current_version(controller, current, candidate, promoted):
    from robot_loop.application.improve import improve_round

    body, tower, prepare, _ = prepared_fake(controller)
    learned_from = []

    def learn(explored, old):
        learned_from.append((len(explored), old))
        return candidate

    r = improve_round(body, current, tower, learn, prepare, lambda t: None, 5, 1, 2, 10.0, "fake", "t", 7, say=lambda _: None)
    assert learned_from == [(len(r.explored), current)] and r.explored
    assert r.promoted is promoted and r.candidate == replace(candidate, version=7)
    assert r.kept is (r.candidate if promoted else current)


def test_each_version_starts_its_kth_eval_cycle_from_the_same_scene_whatever_failed_before(controller):
    from robot_loop.application.improve import improve_round

    body, tower, prepare, starts = prepared_fake(controller)
    explore, evaluate = 1, 3
    r = improve_round(
        body, OFF, tower, lambda eps, old: Policy(version=1), prepare, lambda t: None, 5, explore, evaluate, 10.0,
        "fake", "t", 1, say=lambda _: None,
    )
    current, candidate = starts[explore : explore + evaluate], starts[explore + evaluate :]
    assert [ep.outcome for ep in r.current_eval] != [ep.outcome for ep in r.candidate_eval]
    assert len(current) == evaluate and current == candidate


def test_improve_numbers_every_candidate_afresh_and_keeps_them_all_across_a_restart(monkeypatch, tmp_path, controller):
    import sys

    from robot_loop.application.improve import Round
    from robot_loop.cmd import improve

    verdicts = iter([False, False, True])

    def round_stub(body, policy, tower, learn, prepare, publish, seed, explore, evaluate, mm, source, batch, version, **kw):
        candidate = replace(learn([], policy), version=version, default=Correction(dx=float(version)))
        return Round(candidate if next(verdicts) else policy, candidate, [], [], [])

    monkeypatch.setattr(improve, "improve_round", round_stub)
    for rounds in ("2", "1"):
        monkeypatch.setattr(sys, "argv", ["improve", "--address", controller, "--rounds", rounds, "--out", str(tmp_path)])
        improve.main()
    kept = {p.name: local.load_policy(p).default.dx for p in (tmp_path / "policies").glob("v*.json")}
    tried = {p.name: local.load_policy(p).default.dx for p in (tmp_path / "candidates").glob("v*.json")}
    assert tried == {"v1.json": 1.0, "v2.json": 2.0, "v3.json": 3.0}
    assert kept == {"v0.json": 0.0, "v3.json": 3.0}


def test_each_look_and_snapshot_prints_its_camera_and_vision_times(controller, scene_png, tmp_path, capsys):
    body = RobotBody(controller, CAL, [Camera(scene_png), Camera(scene_png)], tmp_path, vision=sees_one_cube)
    body.look()
    body.snapshot()
    lines = capsys.readouterr().err.splitlines()
    assert any(re.fullmatch(r"look: cam_a \d+\.\d\d s, cam_b \d+\.\d\d s, vision \d+\.\d\d s, total \d+\.\d\d s", ln) for ln in lines)
    assert any(re.fullmatch(r"snapshot: the last look's frames, total \d+\.\d\d s", ln) for ln in lines)
    body.move(-200.0, 400.0, 100.0, 0, 0.0)
    body.snapshot()
    lines = capsys.readouterr().err.splitlines()
    assert any(re.fullmatch(r"snapshot: cam_a \d+\.\d\d s, cam_b \d+\.\d\d s, total \d+\.\d\d s", ln) for ln in lines)


class SlowCamera:
    """A camera whose every read takes `delay` seconds, counting its reads."""

    def __init__(self, image, delay=0.0):
        self.image, self.delay, self.reads = cv2.imread(str(image)), delay, 0

    def read(self, after=None):
        self.reads += 1
        time.sleep(self.delay)
        return self.image

    def close(self):
        pass


def test_the_cameras_are_read_at_the_same_time(controller, scene_png, tmp_path):
    body = RobotBody(controller, CAL, [SlowCamera(scene_png, 0.3), SlowCamera(scene_png, 0.3)], tmp_path, vision=sees_one_cube)
    started = time.monotonic()
    frames, took = body.frames()
    assert time.monotonic() - started < 0.5
    assert all(f is not None for f in frames) and min(took) >= 0.3


def test_a_snapshot_reuses_the_last_looks_frames_until_a_move_arrives(controller, scene_png, tmp_path):
    cams = [SlowCamera(scene_png), SlowCamera(scene_png)]
    body = RobotBody(controller, CAL, cams, tmp_path, vision=sees_one_cube)
    body.look()
    body.snapshot()
    assert [c.reads for c in cams] == [1, 1]
    assert body.move(-200.0, 400.0, 100.0, 0, 0.0) == "arrived"
    body.snapshot()
    assert [c.reads for c in cams] == [2, 2]


@pytest.mark.parametrize(
    ("answers", "outcome", "cause"),
    [
        (["", ""], "not_lifted", "seal_fail"),
        (["", "bogus", "cup_offset"], "not_lifted", "cup_offset"),
        (["dropped drop_in_carry fell"], "dropped", "drop_in_carry"),
        (["placed"], "placed", ""),
    ],
)
def test_an_operator_labels_every_failed_step_with_a_cause(answers, outcome, cause):
    judged = Episode(
        "i",
        "robot",
        0,
        "t",
        Block("khaki", "khaki_tall_2x4", 0, 0, 0, 76.8),
        Target(0, 0),
        Correction(),
        "not_lifted",
        moves=[{"answer": "arrived"}],
    )
    asked = []
    queue = list(answers)
    labelled = robot_run.operator_label(
        lambda p: asked.append(p) or queue.pop(0), lambda _: None
    )(judged)
    assert (labelled.outcome, labelled.cause) == (outcome, cause)
    assert queue == [] and sum("Cause" in p for p in asked) == len(answers) - 1


def test_a_move_the_controller_refuses_answers_with_its_code(controller):
    from robot_client import Robot

    assert Robot(controller).move_to(-600.0, 400.0, 120.0) == "rejected:R10=9"


@pytest.mark.parametrize(
    ("answers", "cause"),
    [
        (["arrived", "rejected:R10=9"], "move_rejected"),
        (["rejected:readback R11"], "move_rejected"),
        (["rejected:limits"], "move_rejected"),
        (["arrived", "timeout"], "out_of_reach"),
        (["arrived"], ""),
    ],
)
def test_a_rejected_move_of_any_kind_is_a_move_rejected_cause(answers, cause):
    assert robot_run.cause_for([{"answer": a} for a in answers]) == cause


@pytest.mark.parametrize(
    ("turns", "cup", "lands"),
    [(False, 0.0, (97.0, 100.0)), (True, 0.0, (100.0, 97.0)), (True, 2.0, (100.0, 97.0)), (True, 20.0, None)],
)
def test_a_held_brick_lands_where_the_wrist_turn_carries_it_and_a_cup_off_its_offset_can_miss(turns, cup, lands):
    from robot_loop.adapters.fake.world import World
    from robot_loop.domain.moves import CUP_GRIP

    kind = next(k for k in block_file.load().values() if 5.0 < k.cup_room < 23.0)
    world = World(blocks=[Block(kind.colour, kind.name, 0.0, 0.0, 0.0, kind.height)], turns=turns, cup=(cup, 0.0))
    world.kinds = {kind.name: kind}
    world.arrived(3.0, 0.0, kind.height - 5, CUP_GRIP, 0.0)
    world.arrived(100.0, 100.0, kind.height + 50, CUP_GRIP, 90.0)
    held = (round(world.blocks[0].x, 6) + 0.0, round(world.blocks[0].y, 6) + 0.0) if world.held == 0 else None
    assert held == lands


def test_the_robot_body_reads_the_pose_only_after_a_grip_a_let_go_or_a_move_that_did_not_arrive(controller, tmp_path):
    body = RobotBody(controller, CAL, [], tmp_path)
    reported = []
    for cup in (0, 0, 1, 1, 1, 2, 0, 0):
        assert body.move(-200.0, 400.0, 100.0, cup, 0.0) == "arrived"
        reported.append(bool(body.state()))
    assert reported == [False, False, True, False, False, True, False, False]
    body.bot.move_to = lambda *a, **k: "timeout"
    body.move(-200.0, 400.0, 100.0, 0, 0.0)
    assert body.state()["tool"]


def in_process_fake(do_get):
    """A fake_robot served in this process whose Handler answers GETs through `do_get(handler, super_get)` first."""
    import importlib.util

    spec = importlib.util.spec_from_file_location("fake_robot", FAKE)
    fake = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fake)

    class Scripted(fake.Handler):
        def do_GET(self):
            return do_get(self, super().do_GET)

    fake.Handler = Scripted
    return fake


@pytest.mark.parametrize(
    ("line", "speed", "answer"),
    [(3, 200, "arrived:late"), (15, 200, "timeout:at target"), (3, 0.01, "timeout")],
)
def test_a_move_whose_arrival_never_reads_back_is_late_only_at_its_pose_with_touch_waiting(tmp_path, line, speed, answer):
    withhold, armed = [False], [False]

    def do_get(handler, super_get):
        path = urllib.parse.unquote(handler.path).lower()
        if withhold[0] and "comset" in path and "sindx=10&" in path and "svalue=1&" in path:
            armed[0] = True
        if armed[0] and "show tasks" in path:
            return handler._send(f"  4  Task:    ATSHELL   Line: 1060  Status:RUNNING\n  6  Task:    TOUCH2   Line: {line}  Status:RUNNING")
        if armed[0] and "numreg" in path:
            return handler._send(handler.ctl.numreg().replace("[10] = 2 ", "[10] = 1 "))
        return super_get()

    fake = in_process_fake(do_get)
    port = free_port()
    srv = fake.serve(port, speed=200)
    try:
        body = RobotBody(f"127.0.0.1:{port}", CAL, [], tmp_path, timeout_s=1.0)
        assert body.move(-200.0, 400.0, 150.0, 0, 0.0) == "arrived"
        withhold[0] = True
        fake.Handler.ctl.speed = speed
        assert body.move(-200.0, 400.0, 100.0, 0, 0.0) == answer
    finally:
        srv.shutdown()


@pytest.mark.parametrize("cup", [1, 2])
def test_a_move_whose_go_is_ignored_at_the_pose_it_already_holds_is_never_late(tmp_path, cup):
    ignore = [False]

    def do_get(handler, super_get):
        if ignore[0] and "comset" in handler.path.lower() and "sValue=1&sIndx=10&" in handler.path:
            return handler._send("ComSet done")
        return super_get()

    fake = in_process_fake(do_get)
    port = free_port()
    srv = fake.serve(port, speed=200)
    try:
        body = RobotBody(f"127.0.0.1:{port}", CAL, [], tmp_path, timeout_s=0.5)
        assert body.move(-200.0, 400.0, 100.0, 0, 0.0) == "arrived"
        ignore[0] = True
        assert body.move(-200.0, 400.0, 100.0, cup, 0.0) == "timeout:at target"
    finally:
        srv.shutdown()


@pytest.mark.parametrize(
    ("tasks", "ready"),
    [
        ("  4  Task:    ATSHELL   Line: 1060  Status:RUNNING\n  6  Task:    TOUCH2   Line: 3  Status:PAUSED", False),
        ("  4  Task:    ATSHELL   Line: 1060  Status:RUNNING\n  6  Task:    TOUCH2   Line: 15  Status:RUNNING", False),
        ("  4  Task:    ATSHELL   Line: 1060  Status:RUNNING\n  6  Task:    TOUCH2   Line: 3  Status:RUNNING", True),
    ],
)
def test_the_controller_is_ready_only_with_touch2_running_at_its_wait_line(tmp_path, tasks, ready):
    def do_get(handler, super_get):
        if "show tasks" in urllib.parse.unquote(handler.path).lower():
            return handler._send(tasks)
        return super_get()

    fake = in_process_fake(do_get)
    port = free_port()
    srv = fake.serve(port, speed=200)
    try:
        assert (RobotBody(f"127.0.0.1:{port}", CAL, [], tmp_path).ready() == "") == ready
    finally:
        srv.shutdown()


def test_touch2s_row_is_read_from_the_real_controllers_task_listing():
    from robot_client import touch_task

    readout = (ROOT / "tests/fixtures/kit/from_robot/robot_readout_1220.txt").read_text()
    assert touch_task(readout) == (3, "PAUSED")
    assert touch_task("  4  Task:    ATSHELL   Line: 1060  Status:RUNNING") is None


def test_the_pose_reads_numbers_written_without_a_leading_digit(tmp_path):
    body = RobotBody("127.0.0.1:9", CAL, [], tmp_path)
    body.bot.get = lambda path, params=None: "X:  -.125   Y:  400.000   Z:  .000\nW:  180.000   P:  .000   R:  39.125"
    assert body.bot.position() == {"x": -0.125, "y": 400.0, "z": 0.0, "w": 180.0, "p": 0.0, "r": 39.125}
    body.bot.taught_point = lambda: {"z": 0.0, "r": 39.125}
    body.bot.position = lambda: {"x": -0.125, "y": 400.0, "z": 0.0}
    assert not body.at(-0.125, 400.0, 0.0, 0.0)


@pytest.mark.parametrize(
    ("answers", "cause"),
    [(["arrived:late", "arrived"], ""), (["arrived", "timeout:at target"], "handshake_lost"), (["timeout"], "out_of_reach")],
)
def test_a_lost_handshake_is_its_own_cause(answers, cause):
    assert robot_run.cause_for([{"answer": a} for a in answers]) == cause


def test_a_move_writes_only_the_registers_that_change_and_reads_them_all_back(controller):
    from robot_client import Robot

    bot = Robot(controller, poll_s=0.01)
    writes = []
    get = bot.get
    bot.get = lambda path, params=None: (writes.append(params["sIndx"]) if "ComSet" in path else None) or get(path, params)
    assert bot.move_to(-175.0, 400.0, 120.0, cup=0, angle=30.0) == "arrived"
    writes.clear()
    assert bot.move_to(-175.0, 400.0, 60.0, cup=1, angle=30.0) == "arrived"
    assert writes == [10, 13, 14, 10]
    assert [bot.get_reg(i) for i in (11, 12, 13, 14, 15)] == [-175.0, 400.0, 60.0, 1, 30.0]


@pytest.mark.parametrize("miss, seen", [(0.0, 400), (1.0, 0)], ids=["always_seen", "never_seen"])
def test_a_world_with_measured_vision_noise_strays_by_its_bias_and_misses_at_its_rate(miss, seen):
    from robot_loop.adapters.fake.world import World

    truth = Block("yellow", "yellow_2x4", -200.0, 300.0, 0.0, 38.4)
    noise = Noise((2.0, -1.0), 0.5, miss)
    world = World(blocks=[truth], bias=(0.0, 0.0), rng=random.Random(3), vision_noise={truth.kind: noise})
    looks = [b for _ in range(400) for b in world.seen()]
    assert len(looks) == seen
    if looks:
        assert fmean(b.x - truth.x for b in looks) == pytest.approx(noise.bias[0], abs=0.1)
        assert fmean(b.y - truth.y for b in looks) == pytest.approx(noise.bias[1], abs=0.1)
