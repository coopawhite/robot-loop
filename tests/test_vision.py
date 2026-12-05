import json
import math
import random
import re
import threading
import time
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
import pytest

import robot_loop.adapters.fake.camera as scene
from robot_loop.adapters import block_file
from robot_loop.adapters.fake.camera import Brick, make_eyes, render
from robot_loop.adapters.fake.world import World
from robot_loop.adapters.robot import calibration, cameras, vision
from robot_loop.adapters.robot.body import COLOUR_LOCK, Camera
from robot_loop.domain.model import Block, BlockKind
from robot_loop.domain.tool import flange_for
from robot_loop.ports import NoSheet

ROOT = Path(__file__).resolve().parents[1]
CAL = calibration.load(ROOT / "calibration/robot.json")
CAMS = [
    cameras.load(ROOT / f"calibration/cameras/{n}.json") for n in ("cam_a", "cam_b")
]
KINDS = block_file.load()
FIT_RMS_MM = 1.35  # the flange's rms over the arm-placed shots, for the bricks look finds
LOOK = vision.make_vision(CAL, CAMS, KINDS)
KHAKI, YELLOW = 76.8, 38.4
STACK = (-325.0, 333.0)
REAL = ROOT / "vendor/lr_mate_starter/event_2026-12-05/camera_views"
ARM = ROOT / "tests/fixtures/arm"
PX_PER_MM = 4.0
SHOTS = sorted(p.parent for p in ARM.glob("*/positions.json"))


def khaki(x, y, angle=0.0, bottom=0.0):
    return Brick("khaki", x, y, angle, bottom, KHAKI)


def yellow(x, y, angle=0.0, bottom=0.0):
    return Brick("yellow", x, y, angle, bottom, YELLOW)


def seen(bricks):
    return LOOK([render(bricks, c, CAL) for c in CAMS])


def nearest(blocks, x, y):
    return min(blocks, key=lambda b: math.dist((b.x, b.y), (x, y)))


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
    ],
    ids=["tower_2", "tower_3", "tower_4"],
)
def test_a_tower_comes_back_as_its_top_brick(tower):
    blocks = seen(tower)
    assert len(blocks) == 1
    assert_matches(blocks[0], tower[-1])


@pytest.mark.parametrize("make", [khaki, yellow])
@pytest.mark.parametrize(
    "pair",
    [((-260, 450, 0), (-132, 450, 0)), ((-200, 420, 0), (-200, 504, 0))],
    ids=["end_to_end", "20mm_apart"],
)
def test_two_bricks_of_one_colour_close_together_are_two_bricks(make, pair):
    bricks = [make(*p) for p in pair]
    blocks = seen(bricks)
    assert len(blocks) == 2
    for brick in bricks:
        assert_matches(nearest(blocks, brick.x, brick.y), brick)


def side_by_side(make, x, y, angle):
    t = math.radians(angle + 90)
    return [make(x, y, angle), make(x + 64 * math.cos(t), y + 64 * math.sin(t), angle)]


@pytest.mark.parametrize(
    "bricks",
    [
        side_by_side(khaki, -200, 420, 0),
        side_by_side(yellow, -200, 420, 0),
        side_by_side(khaki, *STACK, 0),
        side_by_side(khaki, -120, 450, 30),
        side_by_side(yellow, -250, 500, 90),
    ],
    ids=["khaki", "yellow", "khaki_stack_spot", "khaki_30", "yellow_90"],
)
def test_two_bricks_side_by_side_come_back_split_right_or_not_at_all(bricks):
    blocks = seen(bricks)
    assert len(blocks) in (0, 2)
    for brick in bricks if blocks else []:
        assert_matches(nearest(blocks, brick.x, brick.y), brick)


def test_a_brick_whose_colour_sits_in_both_bands_comes_back_as_one_kind(monkeypatch):
    monkeypatch.setitem(scene.COLOURS_HSV, "khaki", ((18, 110, 160), (30, 6, 100)))
    blocks = seen([khaki(-189.5, 514)])
    assert [b.kind for b in blocks] == ["khaki_tall_2x4"]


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
        assert_matches(nearest(blocks, brick.x, brick.y), brick)


@pytest.mark.parametrize("which", [0, 1])
def test_a_missing_or_sheetless_frame_is_refused(which):
    frames = [render([khaki(*STACK)], c, CAL) for c in CAMS]
    blank = frames.copy()
    blank[which] = np.full((1080, 1920, 3), 255, np.uint8)
    missing = frames.copy()
    missing[which] = None
    for bad in (blank, missing):
        with pytest.raises(NoSheet, match=CAMS[which].name):
            LOOK(bad)


@pytest.mark.parametrize(
    "extra",
    [
        replace(KINDS["yellow_2x4_1"], name="teal_1", colour="teal"),
        replace(KINDS["khaki_tall_2x4_1"], name="khaki_2x3_1"),
    ],
    ids=["no_band", "shared_colour"],
)
def test_kinds_the_colours_cant_tell_apart_are_refused(extra):
    with pytest.raises(ValueError, match=extra.colour):
        vision.make_vision(CAL, CAMS, KINDS | {extra.name: extra})


KIT_SHEET_TO_WORLD = (
    11.28,
    -2.82,
)  # the kit's sheet frame sits this far from the arm's WORLD


def test_the_cube_in_the_real_pictures_is_where_the_kit_found_it():
    cube = BlockKind(
        "cube", "orange", (56.0, 56.0), 60.0, 0, 0, 0, 0, 0, 0, "", ""
    )  # the flat top inside rounded edges
    grid = vision.plate_grid(CAL)
    bands = {"orange": (((12, 100, 120), (21, 255, 255)),)}
    pictures = [cv2.imread(str(REAL / f"find_1053_cubes_{s}_raw.jpg")) for s in "AB"]
    views = [vision.view(p, c, CAL, grid, bands) for p, c in zip(pictures, CAMS)]
    ((_, fit),) = vision.find_bricks(views, [cube], CAL, grid)
    kit = (-68.0 + KIT_SHEET_TO_WORLD[0], 426.0 + KIT_SHEET_TO_WORLD[1])
    assert math.dist((fit.x, fit.y), kit) < 5.0


URDF = (
    ROOT / "vendor/lr_mate_starter/event_2026-12-05/cell/urdf/lrmate200ic5l_cell.urdf"
)


def urdf_joint(name: str) -> tuple[list[float], list[float]]:
    """A fixed joint's origin in the cell URDF, as xyz in millimetres and rpy in degrees."""
    m = re.search(rf'name="{name}".*?xyz="([^"]+)" rpy="([^"]+)"', URDF.read_text())
    return [1000 * float(v) for v in m.group(1).split()], [
        math.degrees(float(v)) for v in m.group(2).split()
    ]


def test_the_sims_sheet_and_camera_frames_sit_where_the_calibration_puts_them():
    xyz, rpy = urdf_joint("fanuc_world-sheet")
    assert math.dist(xyz[:2], CAL.to_world(0, vision.SHEET_H_MM)) < 0.1
    assert abs(vision.fold_angle(rpy[2] - CAL.rotation_deg, 360.0)) < 0.01
    for cam in CAMS:
        xyz, _ = urdf_joint(f"fanuc_world-{cam.name}_optical")
        assert math.dist(xyz, cam.pose.position) < 1.0


def shot(name):
    return [cv2.imread(str(ARM / name / f"{c.name}.jpg")) for c in CAMS]


def test_the_empty_sheet_in_the_real_pictures_makes_no_brick_colour():
    for frame in shot("empty"):
        sheet = np.zeros(frame.shape[:2], np.uint8)
        h = np.linalg.inv(vision.pixels_to_sheet(vision.detect_markers(frame)))
        corners = np.float32([[[0, 0], [420, 0], [420, 297], [0, 297]]])
        cv2.fillPoly(sheet, cv2.perspectiveTransform(corners, h).astype(np.int32), 255)
        for band in vision.BANDS.values():
            assert not (vision.colour_mask(frame, band) & sheet).any()


def test_the_real_scatter_shows_two_bricks_of_each_kind_standing_on_the_sheet():
    blocks = LOOK(shot("scatter"))
    assert (
        sorted((b.kind, b.top) for b in blocks)
        == [("khaki_tall_2x4", KHAKI)] * 2 + [("yellow_2x4", YELLOW)] * 2
    )


def centre(brick: dict) -> tuple[float, float]:
    """A measured brick's centre: its x and y, or the cup tip's place when they are the flange's (it has an `r`)."""
    if "r" not in brick:
        return brick["x"], brick["y"]
    a = math.radians(brick["angle"])
    cx, cy = CAL.cup_offset
    return brick["x"] + math.cos(a) * cx - math.sin(a) * cy, brick["y"] + math.sin(
        a
    ) * cx + math.cos(a) * cy


def expected(bricks: list[dict]) -> list[dict]:
    """The bricks the cameras should report from a shot's measured bricks: each tower's top one, with its top height."""
    height = {k.name.rsplit("_", 1)[0]: k.height for k in KINDS.values()}
    out = []
    for b in bricks:
        here = [o for o in bricks if math.dist(centre(o), centre(b)) < 30]
        if all(o["level"] <= b["level"] for o in here):
            out.append(
                {**b, "centre": centre(b), "top": sum(height[o["kind"]] for o in here)}
            )
    return out


MEASURED = [
    s
    for s in SHOTS
    if isinstance(json.loads((s / "positions.json").read_text()).get("bricks"), list)
]


@pytest.mark.parametrize("folder", MEASURED, ids=lambda p: p.name)
def test_each_measured_real_shot_reports_its_bricks_within_5_mm(folder):
    want = expected(json.loads((folder / "positions.json").read_text())["bricks"])
    blocks = LOOK(shot(folder.name))
    assert len(blocks) == len(want)
    for w in want:
        b = nearest(blocks, *w["centre"])
        assert b.kind == w["kind"]
        assert math.dist((b.x, b.y), w["centre"]) < 5.0
        assert abs(b.top - w["top"]) < 5.0


class QueuedWebcam:
    """A webcam whose frames arrive 60 ms after they are taken, at 30 fps; its driver queues eight and holds the newest back."""

    def __init__(self):
        self.queue: list[float] = []
        self.last = time.monotonic()
        self.lock = threading.Lock()
        self.popped = 0.0
        self.released_while_grabbing = None
        self.settings = {}

    def grab(self):
        while True:
            with self.lock:
                now = time.monotonic()
                while self.last + 1 / 30 <= now:
                    self.last += 1 / 30
                    if len(self.queue) < 8:
                        self.queue.append(self.last)
                if len(self.queue) >= 2:
                    self.popped = self.queue.pop(0)
                    return True
            time.sleep(0.002)

    def retrieve(self):
        return True, np.full((1, 1), self.popped - 0.06)

    def set(self, prop, value):
        self.settings[prop] = value
        return True

    def get(self, prop):
        return self.settings.get(prop, 0)

    def release(self):
        self.released_while_grabbing = self.lock.locked()


@pytest.mark.parametrize("settle", [0.0, 0.25])
def test_a_webcam_frame_is_taken_after_the_time_asked_for(settle):
    cam = Camera("0", capture=QueuedWebcam())
    time.sleep(0.5)
    taken = []
    for _ in range(3):
        asked = time.monotonic() + settle
        frame = cam.read(asked)
        taken.append(frame is not None and frame[0, 0] >= asked)
    cam.close()
    assert all(taken)


@pytest.mark.parametrize("name", ["cam_a", "cam_b"])
def test_a_named_webcam_takes_its_own_colour_lock(name):
    webcam = QueuedWebcam()
    Camera("0", name, capture=webcam).close()
    white_balance, exposure = COLOUR_LOCK[name]
    assert webcam.settings[cv2.CAP_PROP_WB_TEMPERATURE] == white_balance
    assert webcam.settings[cv2.CAP_PROP_EXPOSURE] == exposure
    assert webcam.settings[cv2.CAP_PROP_AUTO_WB] == 0


def test_a_webcam_with_no_colour_lock_keeps_its_focus_lock(capsys):
    webcam = QueuedWebcam()
    Camera("0", "cam_c", capture=webcam).close()
    assert webcam.settings[cv2.CAP_PROP_FOCUS] == 0
    assert cv2.CAP_PROP_WB_TEMPERATURE not in webcam.settings
    assert "cam_c has no colour lock" in capsys.readouterr().err


def test_a_webcam_asks_for_mjpg_before_its_size_and_for_30_fps(capsys):
    webcam = QueuedWebcam()
    cam = Camera("0", capture=webcam)
    cam.close()
    asked = list(webcam.settings)
    assert webcam.settings[cv2.CAP_PROP_FOURCC] == cv2.VideoWriter_fourcc(*"MJPG")
    assert asked.index(cv2.CAP_PROP_FOURCC) < min(asked.index(cv2.CAP_PROP_FRAME_WIDTH), asked.index(cv2.CAP_PROP_FRAME_HEIGHT))
    assert webcam.settings[cv2.CAP_PROP_FPS] == 30 and cam.fps == 30
    assert "Warning" not in capsys.readouterr().err


class StubbornWebcam(QueuedWebcam):
    """A webcam whose driver keeps some settings at its own values, as DirectShow does while reporting success."""

    def __init__(self, kept: dict):
        super().__init__()
        self.kept = kept

    def get(self, prop):
        return self.kept.get(prop, super().get(prop))


@pytest.mark.parametrize(
    ("kept", "fps", "says"),
    [
        ({cv2.CAP_PROP_FOURCC: cv2.VideoWriter_fourcc(*"YUY2"), cv2.CAP_PROP_FPS: 5}, 5, "'YUY2' at 1920x1080 and 5 fps"),
        ({cv2.CAP_PROP_FPS: 15}, 15, "'MJPG' at 1920x1080 and 15 fps"),
        ({cv2.CAP_PROP_FRAME_WIDTH: 640, cv2.CAP_PROP_FRAME_HEIGHT: 480}, 30, "'MJPG' at 640x480 and 30 fps"),
    ],
)
def test_a_webcam_that_grants_less_than_asked_warns_and_reports_its_fps(kept, fps, says, capsys):
    cam = Camera("0", capture=StubbornWebcam(kept))
    cam.close()
    assert cam.fps == fps
    err = capsys.readouterr().err
    assert f"Warning: camera 0 runs {says}, not MJPG at 1920x1080 and 30 fps." in err
    assert "camera 0: " + says.replace("'", "") in err


def test_closing_a_webcam_stops_its_reader_before_releasing_it():
    webcam = QueuedWebcam()
    cam = Camera("0", capture=webcam)
    time.sleep(0.1)
    cam.close()
    assert not cam.thread.is_alive() and webcam.released_while_grabbing is False


def test_flange_for_puts_the_cup_on_each_brick_the_arm_placed():
    """Each arm-placed shot's commanded flange, against the flange `flange_for` gives for `look`'s brick at that wrist angle."""
    errors = []
    for folder in MEASURED:
        for b in json.loads((folder / "positions.json").read_text())["bricks"]:
            if "r" in b:
                seen = nearest(LOOK(shot(folder.name)), b["x"], b["y"])
                flange = flange_for(seen.x, seen.y, b["angle"], CAL.cup_offset)
                errors.append(math.dist(flange, (b["x"], b["y"])))
    assert len(errors) >= 8
    assert math.sqrt(sum(e * e for e in errors) / len(errors)) < FIT_RMS_MM


def test_a_seeing_world_reports_the_tower_top_that_vision_finds_in_its_pictures():
    under = Block("khaki", "khaki_tall_2x4", *STACK, 0.0, KHAKI)
    top = Block("yellow", "yellow_2x4", *STACK, 0.0, KHAKI + YELLOW)
    alone = Block("yellow", "yellow_2x4", -54.0, 333.0, 90.0, YELLOW)
    world = World(
        [under, top, alone],
        eyes=make_eyes(CAL, CAMS, KINDS, random.Random(0), noise=2.0),
    )
    seen = world.seen()
    assert [b.kind for b in seen] == ["yellow_2x4", "yellow_2x4"]
    assert sorted(b.top for b in seen) == pytest.approx([alone.top, top.top])
    for truth in (top, alone):
        b = nearest(seen, truth.x, truth.y)
        assert math.dist((b.x, b.y), (truth.x, truth.y)) < 2.0


def test_the_drawn_sheet_puts_every_marker_where_the_layout_says():
    picture = vision.sheet_picture(PX_PER_MM)
    found = vision.detect_markers(picture)
    assert sorted(found) == list(range(24))
    to_sheet = vision.pixels_to_sheet(found)
    for i, corners in found.items():
        mm = cv2.perspectiveTransform(corners[None].astype(np.float64), to_sheet)[0]
        assert np.abs(mm - vision.marker_corners(i)).max() < 1 / PX_PER_MM


@pytest.mark.parametrize("camera", [0, 1])
@pytest.mark.parametrize("colour", ["khaki", "yellow"])
def test_a_brick_one_camera_misses_is_found_by_the_other_at_its_level(camera, colour):
    frames = shot("scatter")
    both = LOOK(frames)
    painted = frames[camera].copy()
    painted[vision.in_band(cv2.cvtColor(painted, cv2.COLOR_BGR2HSV), vision.BANDS[colour]) > 0] = (128, 128, 128)
    seen = LOOK([painted if i == camera else f for i, f in enumerate(frames)])
    assert len(seen) == len(both) == 4
    for b in both:
        nearest = min((s for s in seen if s.kind == b.kind), key=lambda s: math.dist((s.x, s.y), (b.x, b.y)))
        assert math.dist((nearest.x, nearest.y), (b.x, b.y)) < 6.5 and nearest.top == b.top


@pytest.mark.parametrize("camera", [0, 1])
@pytest.mark.parametrize(
    "tower", [[khaki(*STACK)], [khaki(*STACK), khaki(*STACK, bottom=KHAKI)]], ids=["level_0", "tower_2"]
)
def test_a_tower_top_one_camera_misses_is_found_on_the_stack_spot_at_its_level(camera, tower):
    frames = [render(tower, c, CAL) for c in CAMS]
    hsv = cv2.cvtColor(frames[camera], cv2.COLOR_BGR2HSV)
    frames[camera][vision.in_band(hsv, vision.BANDS["khaki"]) > 0] = (128, 128, 128)
    [top] = LOOK(frames)
    assert top.kind == "khaki_tall_2x4" and top.top == len(tower) * KHAKI
    assert math.dist((top.x, top.y), STACK) < 6.0


STACK_SPOT = ROOT / "tests/fixtures/stack_spot"
STACK_LABELS = json.loads((STACK_SPOT / "labels.json").read_text())["pairs"]


@pytest.mark.parametrize("stamp", sorted(STACK_LABELS))
def test_each_labelled_stack_spot_frame_shows_the_khaki_tower_the_cup_left(stamp):
    label = STACK_LABELS[stamp]
    frames = [cv2.imread(str(STACK_SPOT / f"{stamp}-{c.name}.jpg")) for c in CAMS]
    near = [
        b
        for b in LOOK(frames)
        if b.colour == "khaki"
        and math.dist((b.x, b.y), (label["x"], label["y"])) < 40.0
    ]
    if label.get("empty"):
        assert near == []
    else:
        (tower,) = near
        assert math.dist((tower.x, tower.y), (label["x"], label["y"])) < 15.0
        assert tower.top == pytest.approx(label["top"])


@pytest.mark.parametrize(
    "colour, levels",
    [
        ("khaki", [76.8, 153.6, 230.4]),
        ("yellow", [38.4, 76.8, 115.2, 153.6, 192.0, 230.4]),
    ],
)
def test_a_brick_stands_on_the_plate_or_on_bricks_at_least_as_tall(colour, levels):
    kinds = list({k.colour: k for k in KINDS.values()}.values())
    kind = next(k for k in kinds if k.colour == colour)
    assert vision.tops(kind, kinds) == pytest.approx(levels)


@pytest.mark.parametrize(
    "hsv, khaki",
    [
        ((15, 80, 120), True),
        ((12, 130, 80), True),
        ((9, 60, 100), True),
        ((12, 135, 135), False),
        ((9, 130, 140), False),
    ],
    ids=["lit_top", "shaded_top", "red_light_top", "lit_kraft", "red_kraft"],
)
def test_the_khaki_band_takes_a_shaded_top_but_not_lit_kraft_card(hsv, khaki):
    pixel = np.array([[hsv]], np.uint8)
    assert bool(vision.in_band(pixel, vision.BANDS["khaki"]).any()) is khaki
