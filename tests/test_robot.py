import itertools
import json
import math
import random
import socket
import subprocess
import sys
import time
import urllib.request
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
import pytest

from robot_loop.adapters import block_file, local
from robot_loop.adapters.local import Folder
from robot_loop.adapters.robot import calibration, cameras, cell, vision
from robot_loop.adapters.robot.body import Camera, RobotBody, page_pose, to_jpeg
from robot_loop.adapters.robot.calibration import Calibration, Limits
from robot_loop.application import robot_run
from robot_loop.application.attempt import CameraLost
from robot_loop.application.publish import publish_or_keep
from robot_loop.cmd.run_robot import source_for
from robot_loop.domain import camera, collision, stack
from robot_loop.domain.bundle import Telemetry
from robot_loop.domain.collision import Capsule, Cell
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import CUP_GRIP, CUP_LET_GO, CUP_OFF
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
    x, y = CAL.to_world(300, 150)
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
    assert body.move(999, 300, 50, 0, 0) == "rejected"
    assert body.move(-175, 300, 600, 0, 0) == "rejected"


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


def test_a_target_past_the_guard_that_the_controller_cannot_reach_times_out_and_the_body_reports_what_to_fix(
    controller, tmp_path
):
    wide = Calibration(
        CAL.offset, 0.0, Limits((-600, 600), (0, 800), (0, 300)), CAL.targets
    )
    body = RobotBody(controller, wide, [], tmp_path, timeout_s=1.0)
    body.refusal = lambda moves: ""
    assert body.move(-505, 695, 300, 0, 0) == "timeout"
    assert "TOUCH is not running" in body.ready()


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
    assert {"x", "y", "z"} <= set(ep.moves[0]["state"]["tool"])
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
    square = tuple(replace(t, angle=0.0) for t in CAL.targets)
    done = robot_run.run_auto(
        body, Policy(version=0), square, 3, 0.0, "fake", random.Random(1), lambda ep: None, None,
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
    """The fake body with the limit box, readiness check and collision guard answer that runs on an arm need."""

    def __init__(self, controller, limits=CAL.limits, problem="", refused=""):
        from robot_loop.adapters.fake.body import FakeBody
        from robot_loop.adapters.fake.world import World

        self.body, self.limits, self.problem = FakeBody(World(blocks=[], rng=random.Random(2)), controller), limits, problem
        self.refused = refused
        self.sent = []

    def __getattr__(self, name):
        return getattr(self.body, name)

    def move(self, *to):
        self.sent.append(to)
        return self.body.move(*to)

    def ready(self):
        return self.problem

    def refusal(self, moves):
        return self.refused


def tower():
    from robot_loop.domain import stack

    return stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load())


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
        assert bot.move_to(-175.0, 400.0, 120.0, cup=1, angle=30.0) == "rejected"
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


@pytest.mark.parametrize("auto", [False, True])
def test_a_stack_step_the_guard_refuses_stops_the_run_before_the_arm_moves(controller, tmp_path, auto):
    arm = FakeArm(controller, refused="move 5: the wrist camera would hit the trolley handrail")
    arm.scatter(CAL.targets, random.Random(2))
    said = []
    args = (arm, Policy(version=0), tower(), *(() if auto else ("stack", ())), *((1,) if auto else ()), 0.0, "fake")
    runner = robot_run.run_stack_auto if auto else robot_run.run_stack
    done = runner(*args, random.Random(1), lambda ep: None, None, Folder(tmp_path), ask=scripted(["", "q"]), say=said.append)
    assert (done, arm.sent) == ([], [])
    assert any("refused by the collision guard: move 5: the wrist camera" in line for line in said)


TAUGHT_PAGE = (
    "[*POSREG*]$POSREG  Storage: CMOS  Access: RW  : ARRAY[1,100] OF Position Reg\n  [1,21] = ''\n"
    "  Group: 1   Config: N U T, 0, 0, 0\n  X:  -189.485   Y:   473.568   Z:   -74.717\n"
    "  W:  -180.000   P:     0.000   R:    39.125\n  [1,22] = ''\n  X:  0.0   Y:  0.0   Z:  0.0\n"
)


class Recorder:
    """A controller that records every call and reports the flange as the real arm's tool 1 does, straight down in NUT unless told.

    `fail` (cup, "timeout" or "link") makes moves with that cup run but never be acknowledged."""

    def __init__(self, at, down=(-180.0, 0.0), config="N U T", taught=TAUGHT_PAGE, fail=None):
        self.calls, self.at, self.down, self.config, self.taught, self.fail = [], at, down, config, taught, fail

    def move_to(self, x, y, height, cup=0, angle=0.0):
        self.calls.append(("move_to", x, y, height, cup, angle))
        self.at = (x, y, height, angle)
        if self.fail and self.fail[0] == cup:
            if self.fail[1] == "link":
                from robot_client import RobotLinkError

                raise RobotLinkError("the link dropped")
            return "timeout"
        return "arrived"

    def page(self):
        x, y, height, angle = self.at
        config = f"  GROUP: 1   CONFIG: {self.config}, 0, 0, 0\n" if self.config else ""
        return (
            f"Current position:\n{config}  X: {x:.3f}   Y: {y:.3f}   Z: {height - 74.717:.3f}\n"
            f"  W: {self.down[0]:.3f}   P: {self.down[1]:.3f}   R: {angle + 39.125:.3f}\n"
        )

    def position(self):
        self.calls.append(("position",))
        return {k: v for k, v in page_pose(self.page()).items() if k != "config"}

    def get(self, path):
        self.calls.append(("get", path))
        return self.page() if "curpos" in path.lower() else self.taught

    def get_reg(self, index):
        self.calls.append(("get_reg", index))
        return 0.0

    def set_reg(self, index, value):
        self.calls.append(("set_reg", index, value))

    def touch_running(self):
        self.calls.append(("touch_running",))
        return True


def recorded_body(tmp_path, at, seen=(), address="127.0.0.1:9", cell=None, **controller):
    body = RobotBody(address, CAL, [], tmp_path, vision=lambda frames: list(seen), cell=cell)
    body.bot = Recorder(at, **controller)
    return body


def writes(calls):
    return [c for c in calls if c[0] in ("move_to", "set_reg")]


def test_the_1317_carry_never_reaches_the_controller(tmp_path):
    """Issue #73: a brick picked at wrist +75 and placed at -80 turned the wrist 155 deg at 63.4 mm, below the far handrail."""
    start = (120.0, 440.0, 300.0, 0.0)
    body = recorded_body(tmp_path, start, [Block("yellow", "yellow_2x4", -200.0, 350.0, 75.0, 38.4)])
    robot_run.run(
        body, Policy(version=0), (Target(-190.0, 540.0, -80.0),), 1, 0.0, "fake", random.Random(1), lambda ep: None, None,
        Folder(tmp_path / "telemetry"), ask=lambda prompt: "yes" if "yes" in prompt else "", say=lambda s: None,
    )
    sent = [start] + [(x, y, h, a) for name, x, y, h, _, a in (c for c in body.bot.calls if c[0] == "move_to")]
    low_turns = [(p, q) for p, q in itertools.pairwise(sent) if abs(q[3] - p[3]) > 30 and min(p[2], q[2]) < 200]
    assert low_turns == []


def test_the_1317_hover_leaves_the_camera_under_the_handrail_and_a_rise_to_300_hits_it():
    measured, hover = cell.load(), (-190.0, 540.0, 63.4, -80.0)
    camera = next(c for c in collision.placed(measured.tool, -190.0, 540.0, 63.4 + measured.tool_length, -80.0 + measured.bar_yaws[0]) if c.name == "wrist camera")
    centre = [(a + b) / 2 for a, b in zip(camera.a, camera.b)]
    assert math.dist(centre, (-247.0, 742.0, 169.0)) < 10.0
    assert collision.check_move(measured, hover, hover).ok
    rise = collision.check_move(measured, hover, (-190.0, 540.0, 300.0, -80.0))
    assert not rise.ok and "trolley handrail" in rise.reasons[0]


@pytest.mark.parametrize(
    ("at", "to", "why"),
    [
        ((-200.0, 350.0, 63.4, 75.0), (-190.0, 540.0, 63.4, 1, -80.0), "the wrist would turn 155 deg"),
        ((-190.0, 540.0, 63.4, -80.0), (-190.0, 540.0, 300.0, 1, -80.0), "would hit the trolley handrail"),
        ((-200.0, 350.0, 100.0, 0.0), (0.0, 160.0, 50.0, 0, 0.0), "would hit the robot's own shoulder"),
    ],
)
def test_an_unsafe_move_is_refused_before_any_controller_call(tmp_path, capsys, at, to, why):
    body = recorded_body(tmp_path, at)
    assert body.move(*at[:3], 1, at[3]) == "arrived"
    body.bot.calls.clear()
    assert body.move(*to) == "rejected"
    assert body.bot.calls == []
    assert why in capsys.readouterr().err


def test_the_body_reads_where_the_cup_is_against_pr21_until_a_move_arrives(tmp_path):
    body = recorded_body(tmp_path, (-150.0, 420.0, 120.0, 30.0), address="192.0.2.10")
    start, why = body.where()
    assert (start, why) == (pytest.approx((-150.0, 420.0, 120.0, 30.0)), "")
    assert body.move(-150.0, 420.0, 200.0, 0, 30.0) == "arrived"
    body.bot.calls.clear()
    assert (body.where(), body.bot.calls) == (((-150.0, 420.0, 200.0, 30.0), ""), [])


POST = Cell(
    tool=(Capsule((0, 0, 220.283), (0, 0, 250.283), 21, "suction cup"),),
    obstacles=(Capsule((-300, 400, 0), (-300, 400, 60), 5, "post"),),
    bar_yaws=(0.0,),
    tool_length=250.283,
    clearance=15.0,
    self_clearance=10.0,
)


@pytest.mark.parametrize(("before", "uncertain"), [(CUP_OFF, CUP_GRIP), (CUP_GRIP, CUP_LET_GO)])
@pytest.mark.parametrize("failure", ["timeout", "link"])
def test_a_grip_or_let_go_that_is_never_acknowledged_leaves_a_brick_in_the_cup(tmp_path, before, uncertain, failure):
    """Only a held tall brick, hanging 76.8 mm under the cup, would hit the post on the last move."""
    body = recorded_body(tmp_path, (-300.0, 520.0, 150.0, 90.0), cell=POST, fail=(uncertain, failure))
    assert body.move(-300.0, 520.0, 150.0, before, 90.0) == "arrived"
    assert body.move(-300.0, 520.0, 120.0, uncertain, 90.0) == "timeout"
    sent = len(body.bot.calls)
    assert body.move(-300.0, 330.0, 120.0, CUP_OFF, 90.0) == "rejected"
    assert writes(body.bot.calls[sent:]) == []


@pytest.mark.parametrize(
    ("controller", "address", "why"),
    [
        ({"down": (0.0, 90.0)}, "127.0.0.1:9", "the arm's position is outside the guard's model: the tool is not straight down"),
        ({"config": "F U T"}, "192.0.2.10", "the arm is in configuration FUT"),
        ({"taught": TAUGHT_PAGE.replace("N U T", "N D T")}, "192.0.2.10", "PR[21] is outside the guard's model: the arm is in configuration NDT"),
        ({"taught": TAUGHT_PAGE.replace("P:     0.000", "P:    90.000")}, "192.0.2.10", "PR[21] is outside the guard's model: the tool is not straight down"),
        ({"config": ""}, "192.0.2.10", "does not report the arm's configuration"),
    ],
)
def test_a_start_the_model_cannot_stand_for_is_refused_before_any_write(tmp_path, capsys, controller, address, why):
    body = recorded_body(tmp_path, (-200.0, 400.0, 200.0, 0.0), address=address, **controller)
    assert body.move(-200.0, 400.0, 250.0, CUP_OFF, 0.0) == "rejected"
    assert writes(body.bot.calls) == []
    assert why in capsys.readouterr().err


def test_the_poles_stand_under_the_camera_files_and_pole_b_refuses_the_reviewed_pose():
    """#100 review: the merged camera files put the wrist camera 12.99 mm from pole B at this pose."""
    measured = cell.load()
    for name in ("cam_a", "cam_b"):
        x, y, z = cameras.load(cell.CAMERAS / f"{name}.json").pose.position
        assert next(o for o in measured.obstacles if o.name == f"pole of {name}").b == pytest.approx((x, y, z + 325.0))
    pose = (-292.134534, 562.174010, 294.993337, -81.927479)
    verdict = collision.check_move(measured, pose, pose)
    assert not verdict.ok
    assert any(r.startswith("the wrist camera would pass 13 mm from the pole of cam_b") for r in verdict.reasons), verdict.reasons


@pytest.mark.parametrize(("yaw", "yaws", "unmeasured"), [(None, (0.0, 180.0), ("rail", "tool bar direction")), (-174.0, (-174.0,), ("rail",))])
def test_the_cell_file_checks_both_bar_ends_until_the_bar_is_measured(yaw, yaws, unmeasured):
    piece = {"from": [0, 0, 0], "to": [1, 0, 0], "r": 1}
    d = {
        "tool_length_mm": 250.0, "clearance_mm": 15.0, "self_clearance_mm": 10.0, "plate_top_mm": 0.0, "bar_yaw_deg": yaw,
        "tool": [{"name": "cup", **piece}],
        "obstacles": [{"name": "rail", "measured": False, **piece}, {"name": "pole", **piece}],
        "camera_poles": {"cameras": [], "pole_r": 25, "camera_r": 60},
    }
    c = cell.from_dict(d)
    assert (c.bar_yaws, c.unmeasured) == (yaws, unmeasured)


def test_the_pitch_chart_is_a_png(tmp_path):
    from robot_loop.adapters import chart

    chart.write(tmp_path / "chart.png", {"sim": [(0, 0.1), (1, 0.4)], "robot": [(1, 0.25)]},
                {("robot", 1): {0: (2, 4)}, ("sim", 0): {0: (5, 10), 1: (1, 4)}, ("sim", 1): {0: (8, 10), 1: (3, 5), 2: (1, 2)}})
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
