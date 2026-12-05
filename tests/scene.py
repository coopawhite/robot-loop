"""Draws what a camera file's webcam would see: the A3 marker sheet on a grey plate, with shaded box bricks on it."""

import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from robot_loop.adapters.robot.calibration import Calibration
from robot_loop.domain import camera
from robot_loop.domain.camera import CameraSetup

SHEET_PNG = (
    Path(__file__).resolve().parents[1]
    / "vendor/lr_mate_starter/markers/target_sheet_A3_420x297mm.png"
)
COLOURS_HSV = {"khaki": (17, 146, 150), "yellow": (27, 200, 225)}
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


def bgr(colour: str, shade: float) -> tuple[int, int, int]:
    h, s, v = COLOURS_HSV[colour]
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
        (*cal.to_world(x, y), cal.plate_z)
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
        faces.append((hi, b.colour, 1.0))
        for i in range(4):
            faces.append(
                (
                    np.array([lo[i], lo[(i + 1) % 4], hi[(i + 1) % 4], hi[i]]),
                    b.colour,
                    0.7 + 0.08 * i,
                )
            )
    visible = []
    for quad, colour, shade in faces:
        mid = quad.mean(axis=0)
        normal = np.cross(quad[1] - quad[0], quad[2] - quad[0])
        if np.dot(normal, eye - mid) <= 0:
            continue
        visible.append((np.linalg.norm(eye - mid), quad, colour, shade))
    for _, quad, colour, shade in sorted(visible, key=lambda f: -f[0]):
        cv2.fillConvexPoly(
            img,
            np.round(project(quad, cam) * 8).astype(np.int32),
            bgr(colour, shade),
            cv2.LINE_AA,
            3,
        )
    return img
