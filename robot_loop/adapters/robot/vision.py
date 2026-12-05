"""Finds coloured blocks in webcam frames and reports them in robot WORLD millimetres.

`make_vision(calibration, eyes)` returns the one function the body calls; any function with the same signature can replace it.
"""

import math
from collections.abc import Callable

import cv2
import numpy as np

from robot_loop.adapters import block_file
from robot_loop.adapters.robot.calibration import Calibration
from robot_loop.domain.camera import Vec, lift
from robot_loop.domain.judge import SEATED_MM
from robot_loop.domain.model import Block, BlockKind
from robot_loop.domain.stack import kind_of

Vision = Callable[[list[np.ndarray | None]], list[Block]]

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

BRICK_BANDS = {  # blocks.json colour: OpenCV (hue, saturation, value) ranges, read off camera A on 5 December
    "khaki": ((8, 26), (60, 170), (40, 169)),
    "yellow": ((15, 35), (30, 125), (170, 255)),
}
MIN_FIT = 0.85  # the least overlap, per camera, between a brick's outline and the fitted box's
FIT_STEPS = 400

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
    """Every coloured region of the frame outside the brick colours as (colour, outline in pixels)."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    brick = np.zeros(hsv.shape[:2], np.uint8)
    for band in BRICK_BANDS.values():
        brick |= band_mask(hsv, band)
    out = []
    for colour, bands in HUES.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in bands:
            mask |= cv2.inRange(hsv, (lo, MIN_SATURATION, MIN_VALUE), (hi, 255, 255))
        out += [(colour, c) for c in clean(mask & ~brick)]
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


def brick_kinds(kinds: dict[str, BlockKind]) -> dict[str, BlockKind]:
    """One block kind per blocks.json colour that vision can see, keyed by colour."""
    return {k.colour: k for k in kinds.values() if k.colour in BRICK_BANDS}


def band_mask(hsv: np.ndarray, band) -> np.ndarray:
    (h0, h1), (s0, s1), (v0, v1) = band
    return cv2.inRange(hsv, (h0, s0, v0), (h1, s1, v1))


def clean(mask: np.ndarray) -> list[np.ndarray]:
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(
        cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel), cv2.MORPH_CLOSE, kernel
    )
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [c.reshape(-1, 2) for c in contours if cv2.contourArea(c) >= MIN_BLOB_PX]


def brick_blobs(frame: np.ndarray) -> list[tuple[str, np.ndarray]]:
    """Every brick-coloured region of the frame as (blocks.json colour, outline in pixels)."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    return [
        (colour, outline)
        for colour, band in BRICK_BANDS.items()
        for outline in clean(band_mask(hsv, band))
    ]


def on_plate(points: np.ndarray, eye: Vec, plate_z: float) -> np.ndarray:
    """Where the camera at eye sees WORLD points (x, y, height above the plate) on the plate; the inverse of lift."""
    f = (eye[2] - plate_z) / (eye[2] - plate_z - points[:, 2:3])
    return np.asarray(eye[:2]) + (points[:, :2] - np.asarray(eye[:2])) * f


def box_corners(p: np.ndarray, kind: BlockKind) -> np.ndarray:
    """The eight corners of a box with the kind's footprint, centre x, y, long side at yaw degrees, from z0 up to top."""
    x, y, yaw, z0, top = p
    a = math.radians(yaw)
    u = np.array([math.cos(a), math.sin(a)]) * kind.footprint[0] / 2
    v = np.array([-math.sin(a), math.cos(a)]) * kind.footprint[1] / 2
    flat = [
        np.array([x, y]) + su * u + sv * v
        for su, sv in ((1, 1), (1, -1), (-1, -1), (-1, 1))
    ]
    return np.array([(*c, z) for z in (z0, top) for c in flat])


def hull(points: np.ndarray) -> np.ndarray:
    return cv2.convexHull(points.astype(np.float32)).reshape(-1, 2)


def overlap(a: np.ndarray, b: np.ndarray) -> float:
    """Intersection over union of two convex polygons."""
    area_a, area_b = cv2.contourArea(a), cv2.contourArea(b)
    inter = min(
        cv2.intersectConvexConvex(a, b)[0], area_a, area_b
    )  # OpenCV can return more than either area
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


Outline = tuple[Vec, np.ndarray]  # a camera eye and a convex outline on the plate


def fits(
    p: np.ndarray, kind: BlockKind, views: list[Outline], plate_z: float
) -> list[float]:
    """How well a box p explains each camera's outline: the overlap of its silhouette on the plate with the outline."""
    corners = box_corners(p, kind)
    return [overlap(hull(on_plate(corners, eye, plate_z)), seen) for eye, seen in views]


def simplex(cost, start: np.ndarray, scale: np.ndarray, steps: int) -> np.ndarray:
    """The point near start where cost is least, by Nelder and Mead's downhill simplex."""
    pts = [start] + [
        start + np.eye(len(start))[i] * scale[i] for i in range(len(start))
    ]
    vals = [cost(q) for q in pts]
    for _ in range(steps):
        order = np.argsort(vals)
        pts, vals = [pts[i] for i in order], [vals[i] for i in order]
        centre = np.mean(pts[:-1], axis=0)
        r = centre + (centre - pts[-1])
        fr = cost(r)
        if fr < vals[0]:
            e = centre + 2 * (centre - pts[-1])
            fe = cost(e)
            pts[-1], vals[-1] = (e, fe) if fe < fr else (r, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = r, fr
        else:
            c = centre + 0.5 * (pts[-1] - centre)
            fc = cost(c)
            if fc < vals[-1]:
                pts[-1], vals[-1] = c, fc
            else:
                pts = [pts[0] + 0.5 * (q - pts[0]) for q in pts]
                vals = [cost(q) for q in pts]
    return pts[int(np.argmin(vals))]


def fit_box(
    kind: BlockKind, views: list[Outline], plate_z: float, starts: list[np.ndarray]
) -> np.ndarray:
    """The box (x, y, yaw, bottom, top) whose silhouettes best match the outlines, from the best of several starts."""

    def cost(p):
        if p[3] < -SEATED_MM or p[4] < p[3] + kind.height - SEATED_MM:
            return 2.0 * len(views)
        return len(views) - sum(fits(p, kind, views, plate_z))

    scale = np.array([5.0, 5.0, 5.0, 15.0, 15.0])
    return min((simplex(cost, s, scale, FIT_STEPS) for s in starts), key=cost)


def starts_for(
    kind: BlockKind, views: list[Outline], plate_z: float, yaws: list[float]
) -> list[np.ndarray]:
    """Starting boxes on each level of a tower of this kind, at each yaw, centred where the outlines say."""
    out = []
    for level in range(4):
        z0 = level * kind.height
        top = z0 + kind.height
        centres = [
            lift(tuple(seen.mean(axis=0)), eye, plate_z, (z0 + top) / 2)
            for eye, seen in views
        ]
        x, y = np.mean(centres, axis=0)
        out += [np.array([x, y, yaw, z0, top]) for yaw in yaws]
    return out


def outline_yaw(seen: np.ndarray) -> float:
    return footprint(seen)[4]


def mean_angle(angles: list[float], period: float) -> float:
    """The mean of angles that repeat every period degrees, taken on the circle the period wraps onto."""
    k = 360.0 / period
    s = sum(math.sin(math.radians(a * k)) for a in angles)
    c = sum(math.cos(math.radians(a * k)) for a in angles)
    return fold_angle(math.degrees(math.atan2(s, c)) / k, period)


def outlines_in_frame(
    frame: np.ndarray, cal: Calibration, eye: Vec
) -> list[tuple[str, Outline]]:
    """Each brick-coloured blob's convex outline on the plate, in WORLD millimetres, with the camera's eye."""
    h = pixels_to_sheet(detect_markers(frame))
    if h is None:
        return []
    out = []
    for colour, outline in brick_blobs(frame):
        world = np.array([cal.to_world(x, y) for x, y in apply(h, outline)])
        out.append((colour, (eye, hull(world))))
    return out


def brick_fit(
    kind: BlockKind, views: list[Outline], plate_z: float
) -> tuple[np.ndarray, float]:
    """The box that best explains outlines of one brick, and the worst camera's overlap with it."""
    yaws = [outline_yaw(seen) for _, seen in views]
    yaw = mean_angle(yaws, 180.0)
    p = fit_box(
        kind, views, plate_z, starts_for(kind, views, plate_z, [yaw, yaw + 90.0])
    )
    return p, min(fits(p, kind, views, plate_z))


def bricks(
    per_camera: list[list[tuple[str, Outline]]],
    cal: Calibration,
    kinds: dict[str, BlockKind],
) -> list[Block]:
    """The bricks that the outlines show, each fitted to every camera that sees it; a brick under another is left out."""
    by_colour = brick_kinds(kinds)
    single = []
    for cam in per_camera:
        for colour, view in cam:
            p, score = brick_fit(by_colour[colour], [view], cal.plate_z)
            if score >= MIN_FIT:
                single.append((colour, view, p))
    groups: list[list[tuple[str, Outline, np.ndarray]]] = []
    for item in single:
        for g in groups:
            if (
                g[0][0] == item[0]
                and math.dist(g[0][2][:2], item[2][:2]) <= SAME_BLOCK_MM
            ):
                g.append(item)
                break
        else:
            groups.append([item])
    found = []
    for g in groups:
        kind = by_colour[g[0][0]]
        p, score = brick_fit(kind, [view for _, view, _ in g], cal.plate_z)
        if score < MIN_FIT:
            continue
        found.append(
            Block(
                kind.colour,
                kind_of(kind.name),
                round(p[0], 2),
                round(p[1], 2),
                round(fold_angle(p[2], 180.0), 2),
                round(p[4], 2),
            )
        )
    return [
        b
        for b in found
        if not any(
            o.top > b.top + SEATED_MM
            and math.dist((o.x, o.y), (b.x, b.y)) <= SAME_BLOCK_MM
            for o in found
        )
    ]


def tower_levels(
    top: float, order: tuple[str, ...], kinds: dict[str, BlockKind]
) -> int | None:
    """How many blocks of order stand in a tower whose top is measured at top, or None when no count fits."""
    for n in range(1, len(order) + 1):
        height = sum(
            next(k.height for k in kinds.values() if kind_of(k.name) == kind)
            for kind in order[:n]
        )
        if abs(top - height) <= SEATED_MM:
            return n
    return None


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
            round(
                mean_angle(
                    [b.angle for b in g],
                    90.0 if KINDS[g[0].kind][0] == KINDS[g[0].kind][1] else 180.0,
                ),
                2,
            ),
            g[0].top,
        )
        for g in groups
    ]


def make_vision(
    cal: Calibration,
    eyes: list[Vec | None] = (),
    kinds: dict[str, BlockKind] | None = None,
) -> Vision:
    """Vision for frames in camera order; bricks need the eye of the camera behind each frame, from its camera file."""
    kinds = block_file.load() if kinds is None else kinds

    def look(frames: list[np.ndarray | None]) -> list[Block]:
        flat = merge([blocks_in_frame(f, cal) for f in frames if f is not None])
        outlines = [
            outlines_in_frame(f, cal, eye)
            for f, eye in zip(frames, eyes)
            if f is not None and eye is not None
        ]
        return flat + bricks(outlines, cal, kinds)

    return look
