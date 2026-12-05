"""Draws what a camera file's webcam would see: the A3 marker sheet on a grey plate, with shaded box bricks on it.

`make_eyes` turns the pretend table into what the real vision finds in those pictures, from cameras that may have moved."""

import math
import random
from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path

import cv2
import numpy as np

from robot_loop.adapters.robot.calibration import Calibration
from robot_loop.adapters.robot.vision import make_vision
from robot_loop.domain import camera
from robot_loop.domain.camera import CameraSetup
from robot_loop.domain.model import Block, BlockKind

SHEET_PNG = (
    Path(__file__).resolve().parents[3]
    / "vendor/lr_mate_starter/markers/target_sheet_A3_420x297mm.png"
)
COLOURS_HSV = {  # top and side, as the real bricks read on camera A
    "khaki": ((17, 60, 130), (30, 6, 100)),
    "yellow": ((18, 155, 196), (16, 124, 215)),
}
PLATE_BGR = (150, 150, 150)


@dataclass(frozen=True)
class Brick:
    colour: str
    x: float
    y: float
    angle: float
    bottom: float
    height: float
    footprint: tuple[float, float] = (128.0, 64.0)

    @property
    def top(self) -> float:
        return self.bottom + self.height


def bgr(colour: str, side: bool, shade: float) -> tuple[int, int, int]:
    h, s, v = COLOURS_HSV[colour][side]
    px = cv2.cvtColor(np.uint8([[[h, s, round(v * shade)]]]), cv2.COLOR_HSV2BGR)[0, 0]
    return tuple(int(c) for c in px)


def project(points: np.ndarray, cam: CameraSetup) -> np.ndarray:
    right, down, forward = camera.axes(cam.pose)
    rel = points - np.array(cam.pose.position)
    xc, yc, zc = rel @ np.array(right), rel @ np.array(down), rel @ np.array(forward)
    i = cam.intrinsics
    return np.column_stack([i.fx * xc / zc + i.cx, i.fy * yc / zc + i.cy])


def corners(b: Brick, z: float) -> np.ndarray:
    a = math.radians(b.angle)
    c, s = math.cos(a), math.sin(a)
    half = [
        (u * b.footprint[0] / 2, v * b.footprint[1] / 2)
        for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))
    ]
    return np.array(
        [(b.x + du * c - dv * s, b.y + du * s + dv * c, z) for du, dv in half]
    )


def render(bricks: list[Brick], cam: CameraSetup, cal: Calibration) -> np.ndarray:
    """The camera's picture of the plate, the sheet and the bricks, with the bricks drawn far faces first."""
    img = np.full((cam.height, cam.width, 3), PLATE_BGR, np.uint8)
    sheet = cv2.imread(str(SHEET_PNG))
    sh, sw = sheet.shape[:2]
    world = [
        (*cal.to_world(x, y), cal.sheet_z)
        for x, y in ((0, 297), (420, 297), (420, 0), (0, 0))
    ]
    h = cv2.getPerspectiveTransform(
        np.float32([[0, 0], [sw, 0], [sw, sh], [0, sh]]),
        project(np.array(world), cam).astype(np.float32),
    )
    warped = cv2.warpPerspective(
        sheet, h, (cam.width, cam.height), flags=cv2.INTER_AREA
    )
    inside = (
        cv2.warpPerspective(
            np.full((sh, sw), 255, np.uint8), h, (cam.width, cam.height)
        )
        > 127
    )
    img[inside] = warped[inside]

    eye = np.array(cam.pose.position)
    faces = []
    for b in bricks:
        lo, hi = corners(b, cal.plate_z + b.bottom), corners(b, cal.plate_z + b.top)
        faces.append((hi, bgr(b.colour, False, 1.0)))
        for i in range(4):
            side = np.array([lo[i], lo[(i + 1) % 4], hi[(i + 1) % 4], hi[i]])
            faces.append((side, bgr(b.colour, True, 0.9 + 0.04 * i)))
    visible = []
    for quad, colour in faces:
        mid = quad.mean(axis=0)
        normal = np.cross(quad[1] - quad[0], quad[2] - quad[0])
        if np.dot(normal, eye - mid) > 0:
            visible.append((np.linalg.norm(eye - mid), quad, colour))
    for _, quad, colour in sorted(visible, key=lambda f: -f[0]):
        pts = np.round(project(quad, cam) * 8).astype(np.int32)
        cv2.fillConvexPoly(img, pts, colour, cv2.LINE_AA, 3)
    return img


def nudged(cam: CameraSetup, rng: random.Random, mm: float) -> CameraSetup:
    """The camera bumped: its lens and the point it looks at each moved mm in a random direction."""

    def away(p):
        d = np.array([rng.gauss(0, 1) for _ in range(3)])
        return tuple(float(v) for v in np.array(p) + mm * d / np.linalg.norm(d))

    return replace(
        cam,
        pose=replace(
            cam.pose, position=away(cam.pose.position), look_at=away(cam.pose.look_at)
        ),
    )


def exposed(
    img: np.ndarray, rng: random.Random, light: float, sigma: float
) -> np.ndarray:
    """The picture under light times the brightness it was drawn for, with a webcam's sensor noise."""
    noise = np.random.default_rng(rng.getrandbits(32)).normal(0, sigma, img.shape)
    return np.clip(img * light + noise, 0, 255).astype(np.uint8)


def make_eyes(
    cal: Calibration,
    cams: list[CameraSetup],
    kinds: dict[str, BlockKind],
    rng: random.Random,
    moved_mm: float = 0.0,
    noise: float = 0.0,
    light: float = 1.0,
) -> Callable[[list[Block]], list[Block]]:
    """What the real vision reports for blocks on the table: pictures from cameras moved_mm off their files, seen through the files."""
    look = make_vision(cal, cams, kinds)
    actual = [nudged(c, rng, moved_mm) for c in cams]
    footprint = {k.colour: k.footprint for k in kinds.values()}
    height = {k.colour: k.height for k in kinds.values()}

    def eyes(blocks: list[Block]) -> list[Block]:
        bricks = [
            Brick(
                b.colour,
                b.x,
                b.y,
                b.angle,
                b.top - height[b.colour],
                height[b.colour],
                footprint[b.colour],
            )
            for b in blocks
        ]
        return look(
            [exposed(render(bricks, c, cal), rng, light, noise) for c in actual]
        )

    return eyes
