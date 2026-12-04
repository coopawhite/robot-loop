"""Finds coloured blocks in webcam frames and reports them in robot WORLD millimetres.

`make_vision(calibration)` returns the one function the body calls; any function with the same signature can replace it.
"""

import math
from collections.abc import Callable

import cv2
import numpy as np

from robot_loop.adapters.robot.calibration import Calibration
from robot_loop.domain.model import Block

Vision = Callable[[list[np.ndarray]], list[Block]]

SHEET_W_MM, SHEET_H_MM = 420.0, 297.0
MARKER_MM, PITCH_MM = 25.0, 65.0
FIRST_CENTRE_MM = (47.5, 51.0)  # from the left and top edges
MIN_MARKERS = 2

HUES = {  # OpenCV hue, 0 to 179
    "red": ((0, 6), (170, 179)),
    "orange": ((7, 24),),
    "green": ((38, 85),),
    "blue": ((95, 128),),
    "purple": ((129, 165),),
}
MIN_SATURATION, MIN_VALUE = 100, 60
MIN_BLOB_PX = 150

KINDS = {  # kind: (footprint long side, short side, height above the plate), in mm
    "cube": (60.0, 60.0, 60.0),
    "cap_2x2": (64.0, 64.0, 38.4),
    "brick_2x3": (96.0, 64.0, 38.4),
    "brick_2x4": (128.0, 64.0, 38.4),
    "tower_block": (84.0, 84.0, 30.0),
}
LOOKALIKES = ("cube", "cap_2x2")  # the camera cannot tell these apart from above
MAX_FOOTPRINT_ERROR_MM = 20.0
SAME_BLOCK_MM = 25.0


def marker_corners(marker_id: int) -> np.ndarray:
    """The four corners of a sheet marker (top-left, top-right, bottom-right, bottom-left) in sheet millimetres."""
    row, col = divmod(marker_id, 6)
    cx = FIRST_CENTRE_MM[0] + PITCH_MM * col
    cy = SHEET_H_MM - (FIRST_CENTRE_MM[1] + PITCH_MM * row)
    h = MARKER_MM / 2
    return np.array(
        [[cx - h, cy + h], [cx + h, cy + h], [cx + h, cy - h], [cx - h, cy - h]]
    )


def pixels_to_sheet(detected: dict[int, np.ndarray]) -> np.ndarray | None:
    """The homography from image pixels to sheet millimetres, or None when too few sheet markers are visible."""
    ids = [i for i in detected if 0 <= i < 24]
    if len(ids) < MIN_MARKERS:
        return None
    px = np.concatenate([detected[i] for i in ids]).astype(np.float64)
    mm = np.concatenate([marker_corners(i) for i in ids])
    h, _ = cv2.findHomography(px, mm, method=0)
    return h


def apply(h: np.ndarray, points: np.ndarray) -> np.ndarray:
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(pts, h).reshape(-1, 2)


def detect_markers(frame: np.ndarray) -> dict[int, np.ndarray]:
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(gray)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2) for i, c in zip(ids.flatten(), corners)}


def colour_blobs(frame: np.ndarray) -> list[tuple[str, np.ndarray]]:
    """Every coloured region of the frame as (colour, outline in pixels)."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    kernel = np.ones((5, 5), np.uint8)
    out = []
    for colour, bands in HUES.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in bands:
            mask |= cv2.inRange(hsv, (lo, MIN_SATURATION, MIN_VALUE), (hi, 255, 255))
        mask = cv2.morphologyEx(
            cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel), cv2.MORPH_CLOSE, kernel
        )
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out += [
            (colour, c.reshape(-1, 2))
            for c in contours
            if cv2.contourArea(c) >= MIN_BLOB_PX
        ]
    return out


def footprint(points_mm: np.ndarray) -> tuple[float, float, float, float, float]:
    """The centre, long side, short side and long-side angle (degrees) of the smallest rectangle around the points."""
    rect = cv2.minAreaRect(points_mm.astype(np.float32))
    box = cv2.boxPoints(rect)
    edges = [box[(i + 1) % 4] - box[i] for i in range(2)]
    long_edge = max(edges, key=lambda e: float(np.hypot(*e)))
    sides = sorted(float(np.hypot(*e)) for e in edges)
    return (
        *rect[0],
        sides[1],
        sides[0],
        math.degrees(math.atan2(long_edge[1], long_edge[0])),
    )


def fold_angle(angle: float, period: float) -> float:
    """Folds an angle into the half-open range (-period/2, period/2]."""
    a = angle % period
    return a - period if a > period / 2 else a


def classify(long: float, short: float, square_kind: str) -> tuple[str, float] | None:
    """The block kind and height that best match a footprint, or None when nothing is close."""
    kind, (kl, ks, _) = min(
        KINDS.items(), key=lambda kv: abs(kv[1][0] - long) + abs(kv[1][1] - short)
    )
    if abs(kl - long) + abs(ks - short) > MAX_FOOTPRINT_ERROR_MM:
        return None
    if kind in LOOKALIKES:
        kind = square_kind if square_kind in LOOKALIKES else "cube"
    return kind, KINDS[kind][2]


def blocks_in_frame(frame: np.ndarray, cal: Calibration) -> list[Block]:
    h = pixels_to_sheet(detect_markers(frame))
    if h is None:
        return []
    found = []
    for colour, outline in colour_blobs(frame):
        cx, cy, long, short, angle = footprint(apply(h, outline))
        kind = classify(long, short, cal.square_kind)
        if kind is None:
            continue
        period = 90.0 if abs(long - short) < 0.15 * long else 180.0
        x, y = cal.to_world(cx, cy)
        world_angle = fold_angle(angle + cal.rotation_deg, period)
        found.append(
            Block(
                colour,
                kind[0],
                round(x, 2),
                round(y, 2),
                round(world_angle, 2),
                kind[1],
            )
        )
    return found


def merge(per_camera: list[list[Block]]) -> list[Block]:
    """One block per colour and kind and place, averaging what several cameras saw."""
    groups: list[list[Block]] = []
    for blocks in per_camera:
        for b in blocks:
            for g in groups:
                if (g[0].colour, g[0].kind) == (b.colour, b.kind) and math.dist(
                    (g[0].x, g[0].y), (b.x, b.y)
                ) <= SAME_BLOCK_MM:
                    g.append(b)
                    break
            else:
                groups.append([b])
    return [
        Block(
            g[0].colour,
            g[0].kind,
            round(sum(b.x for b in g) / len(g), 2),
            round(sum(b.y for b in g) / len(g), 2),
            g[0].angle,
            g[0].top,
        )
        for g in groups
    ]


def make_vision(cal: Calibration) -> Vision:
    def look(frames: list[np.ndarray]) -> list[Block]:
        return merge([blocks_in_frame(f, cal) for f in frames])

    return look
