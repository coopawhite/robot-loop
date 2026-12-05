import json
import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from robot_loop.adapters import block_file
from robot_loop.adapters.robot import calibration, cameras, vision
from robot_loop.domain import camera
from robot_loop.domain.stack import ORDER

ROOT = Path(__file__).resolve().parents[1]
SHEET_PNG = ROOT / "vendor/lr_mate_starter/markers/target_sheet_A3_420x297mm.png"
FIXTURES = ROOT / "tests/fixtures/arm"
CAL = calibration.load(ROOT / "calibration/robot.json")
SETUPS = [
    cameras.load(ROOT / f"calibration/cameras/{n}.json") for n in ("cam_a", "cam_b")
]
EYES = [s.pose.position for s in SETUPS]
KINDS = block_file.load()
HEIGHT = {"khaki_tall_2x4": 76.8, "yellow_2x4": 38.4}
FACE_HSV = {  # blocks.json colour: (top face, side faces) as OpenCV HSV
    "khaki": ((17, 120, 140), (17, 120, 110)),
    "yellow": ((25, 80, 245), (25, 80, 205)),
}
STUDS_MM = 6.8


def project(setup, points: np.ndarray) -> np.ndarray:
    """WORLD points (x, y, height above the plate) as pixels of the pinhole camera in setup."""
    right, down, forward = camera.axes(setup.pose)
    r = np.array([right, down, forward])
    world = np.column_stack([points[:, :2], points[:, 2] + CAL.plate_z])
    px, _ = cv2.projectPoints(
        world,
        cv2.Rodrigues(r)[0],
        -r @ np.array(setup.pose.position),
        cameras.lens_matrix(setup.intrinsics),
        None,
    )
    return px.reshape(-1, 2)


def sheet_view(setup) -> np.ndarray:
    """The marker sheet on a grey plate as the camera in setup sees it."""
    sheet = cv2.imread(str(SHEET_PNG))
    h, w = sheet.shape[:2]
    corners = [(0, 0), (w, 0), (w, h), (0, h)]
    world = np.array([(*CAL.to_world(u / 10, 297 - v / 10), 0.0) for u, v in corners])
    to_cam = cv2.getPerspectiveTransform(
        np.float32(corners), np.float32(project(setup, world))
    )
    return cv2.warpPerspective(
        sheet, to_cam, (setup.width, setup.height), borderValue=(96, 96, 96)
    )


def bgr(hsv) -> tuple[int, ...]:
    return tuple(
        int(v) for v in cv2.cvtColor(np.uint8([[hsv]]), cv2.COLOR_HSV2BGR)[0, 0]
    )


def render(setup, boxes) -> np.ndarray:
    """The camera's picture of boxes (colour, x, y, yaw, bottom, top) on the sheet, nearer faces drawn over farther ones."""
    img = sheet_view(setup)
    eye = np.array(setup.pose.position)
    kind = KINDS["khaki_tall_2x4_1"]
    for colour, x, y, yaw, z0, top in sorted(
        boxes, key=lambda b: (b[4], -math.dist(eye[:2], b[1:3]))
    ):
        c = vision.box_corners(np.array([x, y, yaw, z0, top]), kind)
        faces = [(c[[4, 5, 6, 7]], 0)] + [
            (c[[i, (i + 1) % 4, (i + 1) % 4 + 4, i + 4]], 1) for i in range(4)
        ]
        lens = eye - (0.0, 0.0, CAL.plate_z)
        for face, side in sorted(
            faces, key=lambda f: -np.linalg.norm(f[0].mean(0) - lens)
        ):
            cv2.fillPoly(
                img,
                [np.round(project(setup, face)).astype(np.int32)],
                bgr(FACE_HSV[colour][side]),
            )
    return img


def brick(colour, x, y, yaw, level=0, on_studs=False):
    """A brick of colour standing on level bricks of the default order, optionally resting on the studs below."""
    kind = "khaki_tall_2x4" if colour == "khaki" else "yellow_2x4"
    z0 = sum(HEIGHT[k] for k in ORDER[:level]) + (STUDS_MM if on_studs else 0.0)
    return (colour, x, y, yaw, z0, z0 + HEIGHT[kind])


def tower(n, x=-325.0, y=333.0, yaw=0.0, wobble=0.0):
    """The bottom n bricks of the default order, each turned wobble degrees more than the one below."""
    return [
        brick(
            "khaki" if ORDER[i].startswith("khaki") else "yellow",
            x,
            y,
            yaw + i * wobble,
            i,
        )
        for i in range(n)
    ]


SCENES = {
    "khaki alone": [brick("khaki", -189.5, 514.0, 90.0)],
    "short brick alone, turned": [brick("yellow", -54.0, 333.0, 30.0)],
    "scatter": [
        brick("khaki", -357.0, 514.0, 80.0),
        brick("khaki", -54.0, 333.0, -15.0),
        brick("yellow", -189.5, 514.0, 95.0),
        brick("yellow", -22.0, 514.0, 60.0),
    ],
    "tower of 2": tower(2),
    "tower of 3": tower(3, wobble=1.0),
    "tower of 4": tower(4),
    "touching": [
        brick("khaki", -200.0, 420.0, 0.0),
        brick("yellow", -200.0, 484.0, 0.0),
    ],
    "on the studs": [*tower(1), brick("khaki", -325.0, 333.0, 0.0, 1, on_studs=True)],
}


def column_tops(boxes):
    """The top box of each column of boxes standing on one another."""
    return [
        b
        for b in boxes
        if not any(o[4] >= b[5] - 1 and math.dist(o[1:3], b[1:3]) < 20 for o in boxes)
    ]


def errors(seen, boxes):
    """For each expected top brick, the seen brick of its colour nearest it and the x/y, top and yaw errors."""
    out = []
    for colour, x, y, yaw, _, top in column_tops(boxes):
        b = min(
            (b for b in seen if b.colour == colour),
            key=lambda b: math.dist((b.x, b.y), (x, y)),
        )
        out.append(
            (
                math.dist((b.x, b.y), (x, y)),
                abs(b.top - top),
                abs(vision.fold_angle(b.angle - yaw, 180.0)),
            )
        )
    return out


@pytest.mark.parametrize("scene", SCENES)
def test_two_cameras_place_each_top_brick_well_enough_to_stack(scene):
    boxes = SCENES[scene]
    look = vision.make_vision(CAL, EYES, KINDS)
    seen = [b for b in look([render(s, boxes) for s in SETUPS]) if b.kind in HEIGHT]
    assert len(seen) == len(column_tops(boxes))
    for xy, top, yaw in errors(seen, boxes):
        assert xy <= 3.0 and top <= 2.0 and yaw <= 2.0


def test_a_brick_on_its_studs_measures_higher_than_a_seated_one():
    look = vision.make_vision(CAL, EYES, KINDS)
    seated = look([render(s, tower(2)) for s in SETUPS])
    resting = look([render(s, SCENES["on the studs"]) for s in SETUPS])
    assert resting[0].top - seated[0].top > STUDS_MM - 2.0


def test_the_tower_top_gives_its_level():
    assert [
        vision.tower_levels(t, ORDER, KINDS) for t in (77.5, 152.0, 193.0, 229.0, 115.0)
    ] == [1, 2, 3, 4, None]


def test_yaw_is_averaged_on_the_doubled_angle():
    assert abs(vision.mean_angle([89.0, -89.0], 180.0)) == pytest.approx(90.0)
    assert vision.mean_angle([10.0, 20.0], 180.0) == pytest.approx(15.0)


def test_khaki_is_not_seen_as_an_orange_cube():
    img = render(SETUPS[0], [brick("khaki", -189.5, 514.0, 90.0)])
    assert vision.blocks_in_frame(img, CAL) == []


@pytest.mark.skipif(
    not (FIXTURES / "positions.json").exists(),
    reason="no labelled arm pictures yet: #21 section 7 adds tests/fixtures/arm/ with positions.json",
)
def test_real_arm_pictures():
    shots = json.loads((FIXTURES / "positions.json").read_text())["shots"]
    look = vision.make_vision(CAL, EYES, KINDS)
    for shot, placed in shots.items():
        frames = [
            cv2.imread(str(FIXTURES / f"{shot}_{n}.jpg")) for n in ("cam_a", "cam_b")
        ]
        seen = [b for b in look(frames) if b.kind in HEIGHT]
        kinds = [p["kind"] for p in placed]
        tops = [
            (k, p)
            for k, p in zip(kinds, placed)
            if not any(
                math.dist((o["x"], o["y"]), (p["x"], p["y"])) < 20
                and o["level"] > p["level"]
                for o in placed
            )
        ]
        assert len(seen) == len(tops), shot
        for kind, p in tops:
            top = sum(
                HEIGHT[kinds[i]]
                for i, o in enumerate(placed)
                if math.dist((o["x"], o["y"]), (p["x"], p["y"])) < 20
            )
            b = min(
                (b for b in seen if b.kind == kind),
                key=lambda b: math.dist((b.x, b.y), (p["x"], p["y"])),
            )
            assert math.dist((b.x, b.y), (p["x"], p["y"])) <= 5.0, shot
            assert abs(b.top - top) <= 5.0, shot
