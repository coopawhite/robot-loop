import json
import math
import random
import re
import socket
import subprocess
import sys
import threading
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
from robot_loop.adapters.robot.body import (
    FORMAT,
    Camera,
    RobotBody,
    Shot,
    held_still,
    to_jpeg,
)
from robot_loop.adapters.robot.calibration import Calibration, Limits
from robot_loop.application import robot_run
from robot_loop.application.attempt import CameraLost
from robot_loop.application.publish import publish_or_keep
from robot_loop.cmd.run_robot import source_for
from robot_loop.domain import camera, stack
from robot_loop.domain.bundle import Telemetry
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import Cup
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


class HeldFrameCapture:
    """A capture that behaves like OpenCV's DirectShow: grab waits for nothing, and retrieve hands back the frame held
    since the previous retrieve before it waits for a new one. Each frame holds the monotonic time it was taken."""

    def __init__(self, held_since: float):
        self.held: float | None = held_since

    def grab(self) -> bool:
        return True

    def retrieve(self):
        if self.held is None:
            time.sleep(0.01)
            taken = time.monotonic()
        else:
            taken, self.held = self.held, None
        return True, np.full((1, 1), taken)

    def set(self, prop, value) -> bool:
        return True

    def get(self, prop) -> float:
        fourcc, width, height, fps = FORMAT
        return {
            cv2.CAP_PROP_FOURCC: cv2.VideoWriter_fourcc(*fourcc),
            cv2.CAP_PROP_FRAME_WIDTH: width,
            cv2.CAP_PROP_FRAME_HEIGHT: height,
            cv2.CAP_PROP_FPS: fps,
        }.get(prop, 0.0)

    def release(self) -> None:
        pass


def test_a_camera_never_returns_the_frame_the_driver_held_since_its_last_read():
    cam = Camera("0", capture=HeldFrameCapture(held_since=time.monotonic() - 60.0))
    try:
        asked = time.monotonic()
        frames = [cam.read(), cam.read()]
    finally:
        cam.close()
    assert all(f[0, 0] >= asked for f in frames)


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


def test_the_body_keeps_a_photo_per_camera_after_each_move_between_its_snapshots(controller, scene_png, tmp_path):
    body = RobotBody(controller, CAL, [Camera(scene_png), Camera(scene_png)], tmp_path, vision=sees_one_cube)
    body.move(-175, 300, 100, 0, 0)
    body.snapshot()
    body.move(-175, 300, 120, 0, 0)
    body.move(-175, 320, 120, 0, 0)
    body.snapshot()
    body.close()
    assert sorted(body.images()) == [f"{when}-{cam}.jpg" for when in ("after", "before", "move01", "move02")
                                     for cam in ("cam_a", "cam_b")]


def test_an_unreachable_target_times_out_and_the_body_reports_what_to_fix(
    controller, tmp_path
):
    wide = Calibration(
        CAL.offset, 0.0, Limits((-600, 600), (0, 800), (0, 300)), CAL.targets
    )
    body = RobotBody(controller, wide, [], tmp_path, timeout_s=1.0)
    answer = body.move(-505, 695, 300, 0, 0)
    assert answer == "timeout" and answer.phase == "faulted"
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
        *(f"move{i:02d}-cam_a.jpg" for i in range(1, len(ep.moves) + 1)),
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


@pytest.mark.parametrize(
    "read, state",
    [
        ({"x": 1.0, "y": 2.0, "z": 3.0, "w": 4.0, "p": 5.0, "r": 6.0},
         {"tool": {"x": 1.0, "y": 2.0, "z": 3.0, "w": 4.0, "p": 5.0, "r": 6.0}}),
        ({"w": 4.0, "p": 5.0, "r": 6.0}, {}),
        ({}, {}),
    ],
)
def test_the_body_reports_no_tool_pose_from_a_partial_read(tmp_path, read, state):
    body = RobotBody("127.0.0.1:9", CAL, [], tmp_path)  # nothing listens on port 9

    class Partial:
        def position(self):
            return read

    body.bot = Partial()
    assert body.state() == state


def test_a_bundle_that_cannot_be_saved_does_not_stop_the_run(tmp_path):
    ep = Episode("e1", "robot", 0, "2026-12-05T01:00:00+00:00", Block("red", "cube", 0, 0, 0, 60), Target(1, 1),
                 Correction(), "placed")
    said = []
    assert publish_or_keep(Telemetry(ep), FailingSink(), FailingSink(), said.append) == ""
    assert "Could not save episode e1" in said[-1]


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


class HeldSink(Folder):
    """A folder whose writes wait until it is let go."""

    def __init__(self, root):
        super().__init__(root)
        self.go = threading.Event()

    def put(self, key, body, content_type):
        self.go.wait(5)
        super().put(key, body, content_type)


@pytest.mark.parametrize("fails", [False, True])
def test_a_bundle_is_published_behind_the_run_and_kept_locally_when_the_upload_fails(tmp_path, fails):
    from robot_loop.application.publish import Behind

    ep = Episode("e1", "robot", 0, "2026-12-05T01:00:00+00:00", Block("red", "cube", 0, 0, 0, 60), Target(1, 1),
                 Correction(), "placed")
    remote, kept = HeldSink(tmp_path / "remote"), Folder(tmp_path / "kept")
    behind = Behind(FailingSink() if fails else remote, kept, say=lambda s: None)
    prefix = publish_or_keep(Telemetry(ep), behind, kept, lambda s: None)
    queued = not (tmp_path / "remote" / prefix / "manifest.json").exists()
    remote.go.set()
    behind.close()
    landed = tmp_path / ("kept" if fails else "remote") / prefix / "manifest.json"
    assert queued and landed.exists()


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
    reseat = replace(ep, note="reseat of e0")
    assert robot_run.parse_verdict("placed", reseat).note == "reseat of e0"
    assert robot_run.parse_verdict("not_seated place_offset one end up", reseat).note == "reseat of e0 one end up"


@pytest.mark.parametrize(("answer", "cause"), [("arrived", "place_offset"), ("rejected", "move_rejected")])
def test_the_operator_label_keeps_the_judges_cause_unless_a_move_failed(answer, cause):
    ep = Episode("e1", "robot", 0, "t", Block("yellow", "yellow_2x4", 0, 0, 0, 38.4), Target(1, 1), Correction(),
                 "not_seated", moves=[{"to": [0, 0, 0, 0, 0], "answer": answer}], cause="place_offset")
    assert robot_run.operator_label(lambda _: "", lambda _: None)(ep).cause == cause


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


def test_an_attended_stack_run_looks_once_at_the_cell_and_once_after_each_step(controller, tmp_path):
    arm = FakeArm(controller)
    arm.scatter(CAL.targets, random.Random(2))
    looks = []

    class Counting:
        def __getattr__(self, name):
            return getattr(arm, name)

        def look(self):
            looks.append(len(arm.sent))
            return arm.look()

    done = robot_run.run_stack(
        Counting(), Policy(version=0), tower(), "stack", (), 0.0, "fake", random.Random(1), lambda ep: None, None,
        Folder(tmp_path), ask=lambda p: "yes" if "yes" in p else "", say=lambda s: None,
    )
    assert len(done) == 4 and looks == [0, *(sum(len(ep.moves) for ep in done[: i + 1]) for i in range(4))]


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
    ("reseats", "outcomes", "built"),
    [(0, ["placed", "not_seated"], 1), (1, ["placed", "not_seated", "placed", "placed", "placed"], 4)],
)
def test_a_stack_run_sets_a_brick_let_go_off_the_studs_down_again_on_the_brick_under_it(controller, reseats, outcomes, built):
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World
    from robot_loop.application.stack_run import stack_run

    rng = random.Random(2)
    body = FakeBody(World(blocks=[], rng=rng), controller)
    tower = stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load(), CAL.park)
    body.scatter(tower.free, rng)
    policy = Policy(version=0, corrections={f"{stack.ORDER[1]}@1": Correction(dx=8.0)})
    steps, placed, why = stack_run(
        body, policy, tower, "stack", (), "fake", lambda t: None, rng, say=lambda _: None, reseats=reseats,
    )
    assert (placed, why == "") == (stack.ORDER[:built], bool(reseats))
    assert [ep.outcome for ep in steps] == outcomes
    if reseats:
        first, again = steps[1], steps[2]
        assert again.note == f"{stack.RESEAT_NOTE}{first.id}"
        assert (again.level, again.stack_id, again.correction) == (1, first.stack_id, Correction())
        assert stack.let_go(again.moves)[:2] == pytest.approx(stack.let_go(steps[0].moves)[:2])
        assert stack.let_go(first.moves)[0] == pytest.approx(first.target.x + 8.0, abs=0.01)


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


@pytest.mark.parametrize(
    ("extra", "cup"),
    [({}, Cup()), ({"grip_press_mm": 12.0}, Cup(grip_press=12.0)), ({"grip_press_mm": 12.0, "cup_hold_mm": 5.0, "push_mm": 3.0}, Cup(12.0, 5.0, 3.0))],
)
def test_the_calibration_gives_the_cup_or_the_default(extra, cup):
    d = json.loads((ROOT / "calibration/fake.json").read_text())
    assert calibration.from_dict({**d, **extra}).cup == cup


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
    """A camera whose every read takes `delay` seconds, counting its reads; a move's photo request is not a read."""

    def __init__(self, image, delay=0.0):
        self.image, self.delay, self.reads = cv2.imread(str(image)), delay, 0

    def read(self, after=None):
        self.reads += 1
        time.sleep(self.delay)
        return self.image

    def request(self, after=None):
        return Shot(0.0, self.image)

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
        (["arrived", "timeout"], "timeout"),
        (["arrived"], ""),
    ],
)
def test_a_rejected_move_of_any_kind_is_a_move_rejected_cause(answers, cause):
    assert robot_run.cause_for([{"answer": a} for a in answers]) == cause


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
        answer = body.move(-200.0, 400.0, 100.0, cup, 0.0)
        assert answer == "timeout:at target" and answer.phase == "not accepted"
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
    [(["arrived:late", "arrived"], ""), (["arrived", "timeout:at target"], "handshake_lost"), (["timeout"], "timeout")],
)
def test_a_lost_handshake_is_its_own_cause(answers, cause):
    assert robot_run.cause_for([{"answer": a} for a in answers]) == cause


def test_a_plain_timeout_is_not_labelled_out_of_reach():
    assert robot_run.cause_for([{"answer": "timeout"}]) == "timeout"
    assert robot_run.cause_for([{"answer": "timeout", "phase": "faulted"}]) == "timeout"
    assert robot_run.cause_for([{"answer": "timeout", "phase": "not accepted"}]) == "timeout"
    assert robot_run.cause_for([{"answer": "timeout", "phase": "running"}]) == "timeout"


@pytest.mark.parametrize(
    ("flag", "seen_go", "task", "alarm", "phase"),
    [
        (2, False, (3, "RUNNING"), False, "completed"),
        (9, True, (3, "RUNNING"), False, "not accepted"),
        (0, False, (3, "RUNNING"), False, "not accepted"),
        (1, True, (3, "RUNNING"), False, "running"),
        (None, True, (19, "RUNNING"), False, "running"),
        (1, True, (19, "PAUSED"), False, "faulted"),
        (1, True, (3, "RUNNING"), True, "faulted"),
        (1, True, None, False, "not accepted"),
    ],
)
def test_the_handshake_phase_is_read_from_the_flag_the_task_and_the_alarm(flag, seen_go, task, alarm, phase):
    from robot_client import handshake_phase

    assert handshake_phase(flag, seen_go, task, alarm) == phase


def test_the_client_records_the_phase_the_pretend_controller_already_shows():
    from robot_client import Robot

    port = free_port()
    srv = in_process_fake(lambda _h, super_get: super_get()).serve(port, speed=200)
    try:
        done = Robot(f"127.0.0.1:{port}", timeout_s=2.0, poll_s=0.02).move_to(-200.0, 400.0, 120.0)
        assert (done, done.phase) == ("arrived", "completed")
    finally:
        srv.shutdown()

    ignore = [True]

    def do_get(handler, super_get):
        if ignore[0] and "comset" in handler.path.lower() and "svalue=1&sindx=10&" in handler.path.lower():
            return handler._send("ComSet done")
        return super_get()

    port = free_port()
    srv = in_process_fake(do_get).serve(port, speed=200)
    try:
        missed = Robot(f"127.0.0.1:{port}", timeout_s=0.3, poll_s=0.02).move_to(-200.0, 400.0, 120.0)
        assert (missed, missed.phase) == ("timeout", "not accepted")
    finally:
        srv.shutdown()

    port = free_port()
    srv = in_process_fake(lambda _h, super_get: super_get()).serve(port, speed=0.01)
    try:
        running = Robot(f"127.0.0.1:{port}", timeout_s=0.3, poll_s=0.02).move_to(-200.0, 400.0, 40.0)
        assert (running, running.phase) == ("timeout", "running")
    finally:
        srv.shutdown()

    port = free_port()
    srv = in_process_fake(lambda _h, super_get: super_get()).serve(port, speed=200)
    try:
        faulted = Robot(f"127.0.0.1:{port}", timeout_s=0.4, poll_s=0.02).move_to(-505.0, 695.0, 300.0)
        assert (faulted, faulted.phase) == ("timeout", "faulted")
    finally:
        srv.shutdown()


def test_an_attempt_records_the_phase_on_the_move():
    from robot_client import MoveResult

    from robot_loop.application.attempt import attempt
    from robot_loop.domain.log import to_line

    class Arm:
        def snapshot(self):
            return ""

        def move(self, *_to):
            return MoveResult("timeout", "running")

        def state(self):
            return {}

        def look(self):
            return []

    ep = attempt(
        Arm(), Policy(version=0), Block("khaki", "khaki_tall_2x4", 0, 0, 0, 76.8), Target(10, 10), "robot", 0, random.Random(0)
    )
    assert ep.outcome == "move_failed"
    assert ep.moves[0]["answer"] == "timeout" and ep.moves[0]["phase"] == "running"
    assert json.loads(to_line(ep))["moves"][0]["phase"] == "running"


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


def test_forever_mode_resets_a_messy_cell_itself_and_runs_stack_runs_with_no_input(controller, tmp_path):
    from robot_loop.domain import reset

    arm = FakeArm(controller)
    arm.world.blocks = [
        Block("khaki", "khaki_tall_2x4", -325.0, 333.0, 0.0, 76.8),
        Block("yellow", "yellow_2x4", -325.0, 333.0, 0.0, 115.2),
        Block("khaki", "khaki_tall_2x4", -100.0, 250.0, 90.0, 76.8),
        Block("yellow", "yellow_2x4", -130.0, 300.0, 0.0, 38.4),
    ]
    sheet = tuple(tuple(map(float, c)) for c in vision.sheet_corners(CAL))
    cell = replace(tower(), park=(100.0, 440.0, 280.0), sheet=sheet)
    area = reset.Area(sheet, CAL.limits.x, (CAL.limits.y[0], reset.PLACE_MAX_Y_MM))
    kept = []
    done, why = robot_run.run_stack_forever(
        arm, Policy(version=0), cell, area, 2, 0.0, "fake", random.Random(4), kept.append, None, Folder(tmp_path),
        say=lambda _: None,
    )
    tasks = [ep.task for ep in done]
    assert why == "" and tasks[:3] == ["reset"] * 3 and tasks.count("stack") == 8 and tasks.count("reset") >= 7
    assert stack.stack_rate(done, 4) == 1.0 and len(kept) == len(done)
    assert all(ep.note.startswith("reset seed ") for ep in done if ep.task == "reset")
    assert all(CAL.limits.allows(*m["to"][:3], m["to"][4]) for ep in done for m in ep.moves)


def forever_cell():
    from robot_loop.domain import reset

    sheet = tuple(tuple(map(float, c)) for c in vision.sheet_corners(CAL))
    area = reset.Area(sheet, CAL.limits.x, (CAL.limits.y[0], reset.PLACE_MAX_Y_MM))
    return replace(tower(), park=(100.0, 440.0, 280.0), sheet=sheet), area


def test_forever_mode_stops_without_asking_after_five_resets_leave_the_cell_unusable(controller, tmp_path):
    arm = FakeArm(controller)
    arm.world.blocks = [Block("khaki", "khaki_tall_2x4", -325.0, 333.0, 0.0, 76.8)]
    lines = []
    done, why = robot_run.run_stack_forever(
        arm, Policy(version=0), *forever_cell(), None, 0.0, "fake", random.Random(4), lambda ep: None,
        None, Folder(tmp_path), say=lines.append,
    )
    assert why == "5 resets in a row left the cell unusable"
    assert [ep.task for ep in done] == ["reset"] and sum("isn't ready after reset" in line for line in lines) == 5


class Pendant(FakeArm):
    """A controller that isn't ready for its first `polls` checks."""

    def __init__(self, controller, polls):
        super().__init__(controller)
        self.polls = polls

    def ready(self):
        self.polls -= 1
        return "TOUCH is stopped" if self.polls >= 0 else ""


@pytest.mark.parametrize("stop_after, tasks", [(None, ["reset"] + ["stack"] * 4), (1, [])])
def test_forever_mode_waits_for_the_controller_and_stops_on_the_stop_file_while_waiting(controller, tmp_path, stop_after, tasks):
    arm, slept = Pendant(controller, polls=3), []
    arm.world.blocks = [
        Block("khaki", "khaki_tall_2x4", -325.0, 333.0, 0.0, 76.8),
        Block("khaki", "khaki_tall_2x4", -60.0, 250.0, 90.0, 76.8),
        Block("yellow", "yellow_2x4", -200.0, 250.0, 90.0, 38.4),
        Block("yellow", "yellow_2x4", -60.0, 400.0, 0.0, 38.4),
    ]
    stopped = (lambda: len(slept) >= stop_after) if stop_after else (lambda: False)
    done, why = robot_run.run_stack_forever(
        arm, Policy(version=0), *forever_cell(), 1, 0.0, "fake", random.Random(4), lambda ep: None,
        None, Folder(tmp_path), say=lambda _: None, stopped=stopped, sleep=slept.append,
    )
    assert (why, [ep.task for ep in done]) == ("", tasks)
    assert slept == [robot_run.READY_POLL_S] * (stop_after or 3)


def test_forever_mode_moves_a_seen_khaki_off_the_spot_of_a_crowded_cell_with_no_record_then_stacks(controller, tmp_path):
    arm = FakeArm(controller)
    arm.world.blocks = [  # the cell the cameras saw at the 07:23 restart, where no place kept GAP_MM
        Block("yellow", "yellow_2x4", -102.0, 371.7, -16.8, 38.4),
        Block("yellow", "yellow_2x4", -257.0, 480.4, -16.4, 38.4),
        Block("khaki", "khaki_tall_2x4", -74.1, 480.5, 13.4, 76.8),
        Block("khaki", "khaki_tall_2x4", -324.0, 335.6, -1.6, 76.8),
    ]
    from robot_loop.domain import reset

    real = calibration.load(ROOT / "calibration/robot.json")
    sheet = tuple(tuple(map(float, c)) for c in vision.sheet_corners(real))
    cell = stack.Tower(stack.ORDER, real.stack, real.targets, block_file.load(), real.park, sheet)
    area = reset.Area(sheet, real.limits.x, (real.limits.y[0], reset.PLACE_MAX_Y_MM))
    step = reset.next_move(arm.world.blocks, cell, area, random.Random(1))
    assert (step.block, step.level) == (arm.world.blocks[3], 0)
    done, why = robot_run.run_stack_forever(
        arm, Policy(version=0), *forever_cell(), 1, 0.0, "fake", random.Random(4), lambda ep: None, None,
        Folder(tmp_path), say=lambda _: None,
    )
    off_spot = [
        ep for ep in done
        if ep.task == "reset" and math.dist((ep.block.x, ep.block.y), (CAL.stack.x, CAL.stack.y)) < stack.ON_SPOT_MM
    ]
    assert why == "" and [(ep.block.kind, ep.outcome) for ep in off_spot] == [("khaki_tall_2x4", "placed")]
    assert [ep.task for ep in done if ep.task == "stack"] == ["stack"] * 4


class BlindToTheSpot(FakeArm):
    """Cameras that miss every brick within 80 mm of the stack spot."""

    def look(self):
        return [b for b in self.body.look() if math.dist((b.x, b.y), (CAL.stack.x, CAL.stack.y)) >= stack.CLEAR_MM]


def test_a_reset_takes_an_unseen_tower_down_blind_from_the_stack_runs_record(controller):
    from robot_loop.application.stack_run import reset_run
    from robot_loop.domain import cell as cells

    arm = BlindToTheSpot(controller)
    arm.world.blocks = [
        Block("khaki", "khaki_tall_2x4", -325.0, 333.0, 0.0, 76.8),
        Block("khaki", "khaki_tall_2x4", -325.0, 333.0, 0.0, 153.6),
        Block("yellow", "yellow_2x4", -60.0, 250.0, 90.0, 38.4),
        Block("yellow", "yellow_2x4", -60.0, 400.0, 0.0, 38.4),
    ]
    cell, area = forever_cell()
    record = [
        stack.Step(Block("khaki", "khaki_tall_2x4", -325.0, 333.0, 0.0, 76.8 * (n + 1)), CAL.stack, n) for n in (0, 1)
    ]
    steps, seen, left = reset_run(
        arm, Policy(version=0), cell, area, "fake", lambda t: None, random.Random(5), "reset seed 5",
        say=lambda _: None, record=record,
    )
    assert [(ep.level, ep.outcome, ep.note) for ep in steps] == [
        (1, "placed", "reset seed 5 blind"), (0, "placed", "reset seed 5 blind"),
    ]
    assert cells.problems(seen, cell, "stack") == [] and left == []


@pytest.mark.parametrize(
    ("previous", "move", "full"),
    [
        ((0.0, 280.0, 88.4), (0.0, 280.0, 38.4, 1), True),  # the grip
        ((-200.0, 440.0, 255.4), (-200.0, 440.0, 197.8, 1), True),  # the held brick at its let-go height
        ((-200.0, 440.0, 197.8), (-200.0, 440.0, 197.8, 1), True),  # a reseat already at its let-go height
        ((0.0, 280.0, 38.4), (0.0, 280.0, 255.4, 1), False),  # the rise with the brick
        ((0.0, 280.0, 255.4), (-200.0, 440.0, 255.4, 1), False),  # the carry
        ((-200.0, 440.0, 197.8), (-200.0, 440.0, 197.8, 2), False),  # the let-go
        ((0.0, 280.0, 88.4), (0.0, 280.0, 38.4, 0), False),
        (None, (0.0, 280.0, 38.4, 1), False),
    ],
)
def test_the_body_photographs_the_grip_and_the_held_brick_before_it_is_let_go(previous, move, full):
    assert held_still(previous, *move) is full


def test_a_full_size_photo_keeps_the_frame_size():
    frame = np.zeros((1080, 1920, 3), np.uint8)
    assert cv2.imdecode(np.frombuffer(to_jpeg(frame, None), np.uint8), cv2.IMREAD_COLOR).shape == frame.shape


@pytest.mark.parametrize(
    ("phantom_top", "why"),
    [(None, ""), (300.0, "the cameras see yellow_2x4 with its top at 300 mm on the stack spot, above the tower the run built")],
)
def test_a_stack_step_the_looks_cannot_plan_comes_from_the_remembered_cell_unless_something_stands_above_the_tower(
    controller, phantom_top, why
):
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World
    from robot_loop.application.stack_run import RELOOKS, stack_run
    from robot_loop.domain import stack

    hidden = range(2, 2 + 1 + RELOOKS)  # every look that plans the second step, the first also judging the first step

    class Blinking(FakeBody):
        looks = 0

        def look(self):
            self.looks += 1
            seen = super().look()
            if self.looks not in hidden:
                return seen
            on_spot = [b for b in seen if math.dist((b.x, b.y), (CAL.stack.x, CAL.stack.y)) <= stack.ON_SPOT_MM]
            phantom = [Block("yellow", "yellow_2x4", CAL.stack.x, CAL.stack.y, 0.0, phantom_top)] if phantom_top else []
            return on_spot + phantom  # the loose blocks go unseen, so no look shows the next block

    rng = random.Random(2)
    body = Blinking(World(blocks=[], rng=rng), controller)
    tower = stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load(), CAL.park)
    body.scatter(tower.free, rng)
    steps, placed, stopped = stack_run(body, Policy(version=0), tower, "stack", (), "fake", lambda t: None, rng, say=lambda _: None)
    assert stopped == why
    if not why:
        assert placed == stack.ORDER
        assert [bool(s.note) for s in steps] == [False, True, False, False]


@pytest.mark.parametrize("unjudged", [True, False])
def test_a_step_whose_after_look_loses_the_cameras_stays_unjudged_and_the_next_look_counts_it(controller, unjudged):
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World
    from robot_loop.application.stack_run import stack_run
    from robot_loop.domain import stack

    class Dropout(FakeBody):
        looks = 0

        def look(self):
            self.looks += 1
            if self.looks == 3:  # the second step's after-look
                raise CameraLost("cam_a gives no picture of the sheet", moved=True)
            return super().look()

    rng = random.Random(2)
    body = Dropout(World(blocks=[], rng=rng), controller)
    tower = stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load(), CAL.park)
    body.scatter(tower.free, rng)
    published = []
    run = lambda: stack_run(body, Policy(version=0), tower, "stack", (), "fake", published.append, rng, say=lambda _: None,
                            unjudged=unjudged)
    if not unjudged:
        with pytest.raises(CameraLost):
            run()
        return
    steps, placed, why = run()
    assert (placed, why) == (stack.ORDER, "")
    assert [ep.level for ep in steps] == [0, 2, 3] and len(published) == 3


@pytest.mark.parametrize(
    ("blocks", "stops"),
    [([Block("yellow", "yellow_2x4", -325.0, 333.0, 0.0, 38.4)], True), ([], False)],
    ids=["brick_on_the_stack_spot", "every_brick_missing"],
)
def test_an_unattended_run_stops_before_moving_only_for_an_unsafe_cell_and_logs_why(controller, blocks, stops):
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World
    from robot_loop.domain import stack

    body = FakeBody(World(blocks=list(blocks), rng=random.Random(1)), controller)
    body.limits = CAL.limits
    tower = stack.Tower(stack.ORDER, CAL.stack, CAL.targets, block_file.load(), CAL.park)
    logged = []
    steps = robot_run.run_stack_auto(body, Policy(version=0), tower, 1, 0.0, "fake", random.Random(1), lambda ep: None,
                                     None, None, ask=lambda p: "" if p.startswith("Stand the blocks") else "q", say=lambda _: None,
                                     log_stop=logged.append)
    assert steps == []
    if stops:
        assert len(logged) == 1 and logged[0].startswith("starting isn't safe: Something is on the stack spot: yellow_2x4")
    else:
        assert not any(reason.startswith("starting isn't safe") for reason in logged)


def test_forever_mode_blind_to_the_stack_spot_builds_from_its_record_and_takes_it_down_top_first(controller, tmp_path):
    arm = BlindToTheSpot(controller)
    arm.world.blocks = [
        Block("khaki", "khaki_tall_2x4", -100.0, 250.0, 90.0, 76.8),
        Block("khaki", "khaki_tall_2x4", -60.0, 400.0, 0.0, 76.8),
        Block("yellow", "yellow_2x4", -200.0, 250.0, 90.0, 38.4),
        Block("yellow", "yellow_2x4", -250.0, 420.0, 0.0, 38.4),
    ]
    done, why = robot_run.run_stack_forever(
        arm, Policy(version=0), *forever_cell(), 3, 0.0, "fake", random.Random(4), lambda ep: None, None,
        Folder(tmp_path), say=lambda _: None,
    )
    assert why == ""
    runs = [[ep.level for ep in done if ep.stack_id == sid] for sid in dict.fromkeys(ep.stack_id for ep in done if ep.stack_id)]
    assert runs == [[0, 1, 2, 3]] * 3
    resets = [i for i, ep in enumerate(done) if ep.task == "reset" and ep.note.endswith("blind")]
    assert [done[i].level for i in resets] == [3, 2, 1, 0] * 2
    assert all(done[i].outcome == "placed" for i in resets)
