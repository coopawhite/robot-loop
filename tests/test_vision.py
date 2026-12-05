import math
import threading
import time
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
import pytest
from scene import Brick, render

from robot_loop.adapters import block_file
from robot_loop.adapters.robot import calibration, cameras, vision
from robot_loop.adapters.robot.body import Camera
from robot_loop.domain.model import BlockKind

ROOT = Path(__file__).resolve().parents[1]
CAL = calibration.load(ROOT / "calibration/robot.json")
CAMS = [
    cameras.load(ROOT / f"calibration/cameras/{n}.json") for n in ("cam_a", "cam_b")
]


def as_yellow(kind: BlockKind) -> BlockKind:
    """The kind as the bricks on the table are coloured: the D2 bricks are yellow."""
    if kind.colour != "off_white":
        return kind
    return replace(kind, name=kind.name.replace("off_white", "yellow"), colour="yellow")


KINDS = {k.name: k for k in map(as_yellow, block_file.load().values())}
LOOK = vision.make_vision(CAL, CAMS, KINDS)
KHAKI, YELLOW = 76.8, 38.4
STACK = (-325.0, 333.0)
REAL = ROOT / "vendor/lr_mate_starter/event_2026-12-05/camera_views"


def khaki(x, y, angle=0.0, bottom=0.0):
    return Brick("khaki", x, y, angle, bottom, KHAKI)


def yellow(x, y, angle=0.0, bottom=0.0):
    return Brick("yellow", x, y, angle, bottom, YELLOW)


def seen(bricks, cams=CAMS):
    return LOOK([render(bricks, c, CAL) for c in cams])


def assert_matches(block, brick):
    assert block.colour == brick.colour
    assert math.dist((block.x, block.y), (brick.x, brick.y)) < 3.0
    assert abs(vision.fold_angle(block.angle - brick.angle, 180.0)) < 1.0
    assert abs(block.top - brick.top) < 5.0


@pytest.mark.parametrize(
    "brick",
    [
        khaki(-54, 333),
        yellow(-357, 514, 90),
        khaki(-189.5, 514, 75),
        yellow(*STACK, -30),
        khaki(-22, 514, 90),
    ],
    ids=[
        "khaki_free_1",
        "yellow_free_2",
        "khaki_turned",
        "yellow_stack_spot",
        "khaki_free_4",
    ],
)
def test_a_brick_alone_is_named_and_placed(brick):
    blocks = seen([brick])
    assert len(blocks) == 1
    assert (
        blocks[0].kind
        == {"khaki": "khaki_tall_2x4", "yellow": "yellow_2x4"}[brick.colour]
    )
    assert_matches(blocks[0], brick)


@pytest.mark.parametrize(
    "tower",
    [
        [khaki(*STACK), khaki(*STACK, bottom=KHAKI)],
        [khaki(*STACK), khaki(*STACK, bottom=KHAKI), yellow(*STACK, bottom=2 * KHAKI)],
        [
            khaki(*STACK),
            khaki(*STACK, bottom=KHAKI),
            yellow(*STACK, bottom=2 * KHAKI),
            yellow(*STACK, bottom=2 * KHAKI + YELLOW),
        ],
        [khaki(*STACK), yellow(-322, 335, 2, bottom=KHAKI + 6.8)],
    ],
    ids=["tower_2", "tower_3", "tower_4", "on_its_studs"],
)
def test_a_tower_comes_back_as_its_top_brick_with_its_measured_top(tower):
    blocks = seen(tower)
    assert len(blocks) == 1
    assert_matches(blocks[0], tower[-1])


def test_four_scattered_bricks_are_each_found_once():
    scatter = [
        khaki(-54, 333),
        yellow(-357, 514, 90),
        khaki(-189.5, 514, 80),
        yellow(-22, 514, 95),
    ]
    blocks = seen(scatter)
    assert len(blocks) == 4
    for brick in scatter:
        assert_matches(
            min(blocks, key=lambda b: math.dist((b.x, b.y), (brick.x, brick.y))), brick
        )


def test_a_frame_without_the_sheet_sees_nothing():
    blank = np.full((1080, 1920, 3), 255, np.uint8)
    cv2.rectangle(blank, (800, 400), (1000, 500), (40, 200, 225), -1)
    assert LOOK([blank, None]) == []


def test_the_cube_in_the_real_pictures_is_where_the_kit_found_it():
    cube = BlockKind(
        "cube", "orange", (56.0, 56.0), 60.0, 0, 0, 0, 0, "", ""
    )  # the flat top inside rounded edges
    grid = vision.plate_grid(CAL)
    bands = {"orange": ((12, 100, 120), (21, 255, 255))}
    views = [
        vision.view(
            cv2.imread(str(REAL / f"find_1053_cubes_{s}_raw.jpg")), c, CAL, grid, bands
        )
        for s, c in zip("AB", CAMS)
    ]
    ((_, fit),) = vision.find_bricks(views, [cube], CAL, grid)
    assert math.dist((fit.x, fit.y), (-68.0, 426.0)) < 5.0
    assert abs(fit.top - 60.0) < 5.0


class QueuedWebcam:
    """A webcam whose driver captures at 30 fps and queues up to eight frames, dropping newer ones, as on Windows."""

    def __init__(self):
        self.queue: list[float] = []
        self.last = time.monotonic()
        self.lock = threading.Lock()
        self.popped = 0.0

    def fill(self):
        now = time.monotonic()
        while self.last + 1 / 30 <= now:
            self.last += 1 / 30
            if len(self.queue) < 8:
                self.queue.append(self.last)

    def grab(self):
        while True:
            with self.lock:
                self.fill()
                if self.queue:
                    self.popped = self.queue.pop(0)
                    return True
            time.sleep(0.002)

    def retrieve(self):
        return True, np.full((1, 1), self.popped)

    def read(self):
        self.grab()
        return self.retrieve()

    def set(self, prop, value):
        return True

    def release(self):
        pass


@pytest.mark.parametrize("settle", [0.0, 0.25])
def test_a_webcam_frame_is_taken_after_the_time_asked_for(settle):
    cam = Camera("0", capture=QueuedWebcam())
    time.sleep(0.5)
    arrived = time.monotonic()
    frame = cam.read(arrived + settle)
    cam.close()
    assert frame is not None and frame[0, 0] >= arrived + settle
