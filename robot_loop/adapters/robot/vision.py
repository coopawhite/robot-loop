"""Finds the challenge bricks in webcam frames and reports each one's place, angle and measured top in robot WORLD millimetres.

`make_vision(cal, cameras, kinds)` returns the function the body calls; frame i comes from the camera file cameras[i].
"""

import math
import sys
from collections.abc import Callable
from dataclasses import dataclass, replace

import cv2
import numpy as np

from robot_loop.adapters.robot.calibration import Calibration
from robot_loop.domain.camera import CameraSetup, Vec, lift
from robot_loop.domain.model import Block, BlockKind
from robot_loop.domain.stack import ON_SPOT_MM, kind_of
from robot_loop.ports import NoSheet

Vision = Callable[[list[np.ndarray | None]], list[Block]]

SHEET_W_MM, SHEET_H_MM = 420.0, 297.0
MARKER_MM, PITCH_MM = 25.0, 65.0
FIRST_CENTRE_MM = (47.5, 51.0)  # from the left and top edges
MIN_MARKERS = 2

BANDS = {  # colour: OpenCV HSV (low, high) boxes, hue 0 to 179; a tie between bands goes to the first
    "khaki": (
        ((10, 32, 80), (24, 120, 175)),
        ((8, 32, 80), (9, 90, 175)),  # a khaki top in red light off a nearby box
        # a khaki top in shade; lit kraft card reads S 125 to 140 at V 130 and up
        ((8, 121, 65), (20, 150, 100)),
    ),
    "yellow": (((12, 105, 140), (21, 255, 255)),),
}
PLATE_MARGIN_MM = 200.0  # a tall tower's top lands this far past the sheet on the plate
MIN_BLOB_MM2 = 1500.0
MIN_IOU = 0.6
OTHER_COLOUR_SHARE = 0.2  # a one-camera brick is dropped when the other camera sees another colour over this much of it
ERASE_PX = 4  # an erased outline also takes this many grid pixels around it
UNDER_MM = 50.0  # a brick this close below a higher one is inside its tower
SPLIT_MARGIN = (
    0.02  # two cuts of one square that score closer than this can't be told apart
)
TALLEST_MM = 240.0
START_MARGIN_MM = (
    64.0  # a fit starts only from points on the sheet or this far outside its edge
)
NEIGHBOURHOOD_PX = (
    31  # a pixel in two bands goes to the colour more common in this square around it
)
BEST_STARTS = (
    3  # the fit refines only this many of its scored starting guesses at each top
)


@dataclass(frozen=True)
class Grid:
    """A top-down picture of the plate: pixel (u, v) is WORLD (x0 + u / res, y1 - v / res)."""

    x0: float
    y1: float
    width: int
    height: int
    res: float = 1.0

    def to_px(self, xy: np.ndarray) -> np.ndarray:
        xy = np.asarray(xy, float)
        return np.column_stack(
            [(xy[:, 0] - self.x0) * self.res, (self.y1 - xy[:, 1]) * self.res]
        )

    def to_world(self, uv: np.ndarray) -> np.ndarray:
        uv = np.asarray(uv, float)
        return np.column_stack(
            [self.x0 + uv[:, 0] / self.res, self.y1 - uv[:, 1] / self.res]
        )


@dataclass(frozen=True)
class View:
    """What one camera saw, as soft colour masks on the plate grid, and where its lens is."""

    masks: dict[str, np.ndarray]
    eye: Vec
    unknown: np.ndarray | None = (
        None  # grid pixels a brick already found covers, which count for nothing
    )


@dataclass(frozen=True)
class Fit:
    x: float
    y: float
    angle: float
    bottom: float
    top: float
    iou: float


def marker_corners(marker_id: int) -> np.ndarray:
    """The four corners of a sheet marker (top-left, top-right, bottom-right, bottom-left) in sheet millimetres."""
    row, col = divmod(marker_id, 6)
    cx = FIRST_CENTRE_MM[0] + PITCH_MM * col
    cy = SHEET_H_MM - (FIRST_CENTRE_MM[1] + PITCH_MM * row)
    h = MARKER_MM / 2
    return np.array(
        [[cx - h, cy + h], [cx + h, cy + h], [cx + h, cy - h], [cx - h, cy - h]]
    )



def sheet_picture(px_per_mm: float = 4.0) -> np.ndarray:
    """The A3 marker sheet as a BGR picture, its top edge first, as the markers' layout gives it."""
    img = np.full((round(SHEET_H_MM * px_per_mm), round(SHEET_W_MM * px_per_mm)), 255, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    side = round(MARKER_MM * px_per_mm)
    for i in range(24):
        left, top = marker_corners(i)[0]
        u, v = round(left * px_per_mm), round((SHEET_H_MM - top) * px_per_mm)
        img[v : v + side, u : u + side] = cv2.aruco.generateImageMarker(dictionary, i, side)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

def pixels_to_sheet(detected: dict[int, np.ndarray]) -> np.ndarray | None:
    """The homography from image pixels to sheet millimetres, or None when too few sheet markers are visible."""
    ids = [i for i in detected if 0 <= i < 24]
    if len(ids) < MIN_MARKERS:
        return None
    px = np.concatenate([detected[i] for i in ids]).astype(np.float64)
    mm = np.concatenate([marker_corners(i) for i in ids])
    h, _ = cv2.findHomography(px, mm, method=0)
    return h


def detect_markers(frame: np.ndarray) -> dict[int, np.ndarray]:
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(gray)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2) for i, c in zip(ids.flatten(), corners)}


def sheet_corners(cal: Calibration) -> np.ndarray:
    return np.array(
        [
            cal.to_world(x, y)
            for x, y in (
                (0, 0),
                (SHEET_W_MM, 0),
                (SHEET_W_MM, SHEET_H_MM),
                (0, SHEET_H_MM),
            )
        ]
    )


def plate_grid(cal: Calibration) -> Grid:
    """The plate around the sheet, wide enough to hold where a tower's top lands."""
    corners = sheet_corners(cal)
    lo, hi = (
        corners.min(axis=0) - PLATE_MARGIN_MM,
        corners.max(axis=0) + PLATE_MARGIN_MM,
    )
    return Grid(float(lo[0]), float(hi[1]), round(hi[0] - lo[0]), round(hi[1] - lo[1]))


def on_sheet(cal: Calibration, x: float, y: float, margin: float = 0.0) -> bool:
    """Whether a WORLD point lies on the sheet, or within margin mm outside its edge."""
    return (
        cv2.pointPolygonTest(sheet_corners(cal).astype(np.float32), (x, y), True)
        >= -margin
    )


def in_band(hsv: np.ndarray, band: tuple) -> np.ndarray:
    """The pixels inside any of a band's HSV boxes."""
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in band:
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lo, hi))
    return mask


def colour_mask(frame: np.ndarray, band: tuple) -> np.ndarray:
    return colour_masks(frame, {"band": band})["band"]


def colour_masks(frame: np.ndarray, bands: dict) -> dict[str, np.ndarray]:
    """One mask per colour, with each pixel in at most one: a pixel in two bands goes to the colour more common around it."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    order = sorted(
        bands, key=lambda c: list(BANDS).index(c) if c in BANDS else len(BANDS)
    )
    raw = {c: in_band(hsv, bands[c]) for c in order}
    pure = {}
    for c in order:
        other = np.zeros_like(raw[c])
        for o in order:
            if o != c:
                other = cv2.bitwise_or(other, raw[o])
        pure[c] = cv2.bitwise_and(raw[c], cv2.bitwise_not(other))
    around = {c: cv2.blur(pure[c], (NEIGHBOURHOOD_PX, NEIGHBOURHOOD_PX)) for c in order}
    kernel = np.ones((5, 5), np.uint8)
    masks, claimed = {}, np.zeros(hsv.shape[:2], np.uint8)
    for c in order:
        rivals = [around[o] for o in order if o != c]
        wins = np.full(hsv.shape[:2], 255, np.uint8)
        for r in rivals:
            wins = cv2.bitwise_and(wins, cv2.compare(around[c], r, cv2.CMP_GE))
        mask = cv2.bitwise_and(raw[c], cv2.bitwise_or(pure[c], wins))
        mask = cv2.bitwise_and(mask, cv2.bitwise_not(claimed))
        claimed = cv2.bitwise_or(claimed, mask)
        masks[c] = cv2.morphologyEx(
            cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel), cv2.MORPH_CLOSE, kernel
        )
    return masks


def image_to_grid(h_sheet: np.ndarray, cal: Calibration, grid: Grid) -> np.ndarray:
    """The homography from image pixels to plate grid pixels."""
    c, s = (
        math.cos(math.radians(cal.rotation_deg)),
        math.sin(math.radians(cal.rotation_deg)),
    )
    sheet_to_world = np.array(
        [[c, -s, cal.offset[0]], [s, c, cal.offset[1]], [0, 0, 1]]
    )
    world_to_grid = np.array(
        [
            [grid.res, 0, -grid.x0 * grid.res],
            [0, -grid.res, grid.y1 * grid.res],
            [0, 0, 1],
        ]
    )
    return world_to_grid @ sheet_to_world @ h_sheet


def view(
    frame: np.ndarray, camera: CameraSetup, cal: Calibration, grid: Grid, bands: dict
) -> View | None:
    """The frame's colour masks laid on the plate, or None when the sheet is not in view."""
    h = pixels_to_sheet(detect_markers(frame))
    if h is None:
        return None
    m = image_to_grid(h, cal, grid)
    reach = reachable(cal, camera.pose.position, grid)
    masks = {
        c: cv2.min(
            cv2.warpPerspective(
                mask, m, (grid.width, grid.height), flags=cv2.INTER_LINEAR
            ),
            reach,
        )
        for c, mask in colour_masks(frame, bands).items()
    }
    return View(masks, camera.pose.position)


def reachable(cal: Calibration, eye: Vec, grid: Grid) -> np.ndarray:
    """The grid pixels where the camera at eye can see part of a brick standing on the sheet, up to the tallest tower."""
    points = np.array(
        [(x, y, h) for h in (0.0, TALLEST_MM) for x, y in sheet_corners(cal)]
    )
    hull = cv2.convexHull(
        grid.to_px(drop(points, eye, cal.plate_z)).astype(np.float32)
    ).reshape(-1, 2)
    mask = np.zeros((grid.height, grid.width), np.uint8)
    cv2.fillConvexPoly(mask, np.round(hull).astype(np.int32), 255)
    return mask


def drop(points: np.ndarray, eye: Vec, plate_z: float) -> np.ndarray:
    """Where the camera at eye sees each (x, y, height above the plate) point on the plate."""
    f = (eye[2] - plate_z) / (eye[2] - plate_z - points[:, 2])
    return np.column_stack(
        [eye[0] + (points[:, 0] - eye[0]) * f, eye[1] + (points[:, 1] - eye[1]) * f]
    )


def box_corners(fit: Fit, footprint: tuple[float, float]) -> np.ndarray:
    a = math.radians(fit.angle)
    c, s = math.cos(a), math.sin(a)
    half = [
        (u * footprint[0] / 2, v * footprint[1] / 2)
        for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))
    ]
    xy = [(fit.x + du * c - dv * s, fit.y + du * s + dv * c) for du, dv in half]
    return np.array([(x, y, z) for z in (fit.bottom, fit.top) for x, y in xy])


def silhouette(fit: Fit, footprint, eye: Vec, plate_z: float, grid: Grid) -> np.ndarray:
    """The box's outline on the plate as the camera at eye sees it, in grid pixels."""
    px = grid.to_px(drop(box_corners(fit, footprint), eye, plate_z))
    return cv2.convexHull(px.astype(np.float32)).reshape(-1, 2)


SHIFT = 3  # sub-pixel bits for cv2 polygon drawing
NEAR_PX = (
    15  # the overlap counts mask pixels within this many grid pixels of the outline
)


def iou(
    outline: np.ndarray, mask: np.ndarray, keep: np.ndarray, origin: tuple[int, int]
) -> float:
    """The soft overlap of a filled outline with the part of a mask window near it; origin is the window's top-left grid pixel."""
    pts = np.round((outline - origin) * (1 << SHIFT)).astype(np.int32)
    drawn, near = np.zeros_like(mask), np.zeros_like(mask)
    cv2.fillConvexPoly(drawn, pts, 255, cv2.LINE_AA, SHIFT)
    drawn = cv2.min(drawn, keep)
    cv2.fillConvexPoly(near, pts, 255, cv2.LINE_8, SHIFT)
    cv2.polylines(near, [pts], True, 255, 2 * NEAR_PX, cv2.LINE_8, SHIFT)
    seen = cv2.min(mask, near)
    union = cv2.sumElems(cv2.max(drawn, seen))[0]
    return cv2.sumElems(cv2.min(drawn, seen))[0] / union if union else 0.0


def window(
    outlines: list[np.ndarray], grid: Grid, margin: float = 60.0
) -> tuple[int, int, int, int]:
    pts = np.concatenate(outlines)
    m = margin * grid.res
    u0, v0 = np.maximum(np.floor(pts.min(axis=0) - m), 0).astype(int)
    u1 = int(min(math.ceil(pts[:, 0].max() + m), grid.width))
    v1 = int(min(math.ceil(pts[:, 1].max() + m), grid.height))
    return u0, v0, u1, v1


def descend(
    cost, start: np.ndarray, steps: np.ndarray, min_step: float
) -> tuple[np.ndarray, float]:
    """A pattern search: tries each step up and down, keeps any that lowers the cost, and halves the steps when none does."""
    p, c, s = start.astype(float), cost(start), steps.astype(float)
    while s.max() >= min_step:
        better = False
        for i in np.flatnonzero(s):
            for d in (s[i], -s[i]):
                q = p.copy()
                q[i] += d
                cq = cost(q)
                if cq < c:
                    p, c, better = q, cq, True
                    break
        if not better:
            s = s / 2
    return p, c


def fold_angle(angle: float, period: float) -> float:
    """Folds an angle into the half-open range (-period/2, period/2]."""
    a = angle % period
    return a - period if a > period / 2 else a


def tops(kind: BlockKind, kinds: list[BlockKind]) -> list[float]:
    """The heights a brick's top can stand at: on the plate, or on a tower of known bricks each at least as tall as it."""
    under = [k.height for k in kinds if k.height >= kind.height - 0.5]
    surfaces = {0.0}
    while (
        grown := {
            round(s + h, 1)
            for s in surfaces
            for h in under
            if s + h + kind.height <= TALLEST_MM
        }
        - surfaces
    ):
        surfaces |= grown
    return sorted(round(s + kind.height, 1) for s in surfaces)


def start_points(
    seed: np.ndarray, kind: BlockKind, grid: Grid
) -> list[tuple[tuple[float, float], float]]:
    """Plate points and angles to start a fit from: the blob's centre, and its ends when it is bigger than one brick."""
    (cu, cv), (w, h), _ = rect = cv2.minAreaRect(seed.astype(np.float32))
    box = cv2.boxPoints(rect)
    edges = sorted(
        [box[1] - box[0], box[2] - box[1]], key=lambda e: -float(np.hypot(*e))
    )
    angle = math.degrees(math.atan2(-edges[0][1], edges[0][0]))
    long_px, short_px = max(w, h), min(w, h)
    if long_px * short_px <= 1.5 * kind.footprint[0] * kind.footprint[1] * grid.res**2:
        return [(tuple(grid.to_world(np.array([[cu, cv]]))[0]), angle)]
    along, across = (e / np.hypot(*e) for e in edges)
    reach_long = max(0.0, long_px - kind.footprint[1] * grid.res) / 2
    reach_short = max(0.0, short_px - kind.footprint[1] * grid.res) / 2
    centres = [
        np.array([cu, cv]) + i * reach_long * along + j * reach_short * across
        for i in (-1, 0, 1)
        for j in (-1, 0, 1)
    ]
    return [
        (tuple(grid.to_world(c[None])[0]), angle + turn)
        for c in centres
        for turn in (0.0, 90.0)
    ]


def fit_brick(
    seed: np.ndarray,
    seed_eye: Vec,
    views: list[View],
    colour: str,
    kind: BlockKind,
    cal: Calibration,
    grid: Grid,
    levels: list[float],
) -> Fit | None:
    """The brick whose outline best matches the colour in every view, starting from one blob, or None when a view lacks it.

    Its top stands at one of levels; below the top, as much of the box shows as the colour covers.
    """
    plate_z = cal.plate_z
    starts = [
        Fit(
            *lift(centre, seed_eye, plate_z, top - depth / 2),
            angle,
            top - depth,
            top,
            0.0,
        )
        for centre, angle in start_points(seed, kind, grid)
        for top in levels
        for depth in (0.0, kind.height)
    ]
    starts = [f for f in starts if on_sheet(cal, f.x, f.y, START_MARGIN_MM)]
    if not starts:
        return None

    for v in views:
        u0, v0, u1, v1 = window(
            [silhouette(f, kind.footprint, v.eye, plate_z, grid) for f in starts], grid
        )
        if (
            v.masks[colour][v0:v1, u0:u1].sum(dtype=np.int64) / 255
            < 0.2 * kind.footprint[0] * kind.footprint[1] * grid.res**2
        ):
            return None

    def score(outline: np.ndarray, v: View) -> float:
        u0, v0, u1, v1 = window([outline], grid, (NEAR_PX + 2) / grid.res)
        mask = v.masks[colour][v0:v1, u0:u1]
        keep = (
            np.full_like(mask, 255)
            if v.unknown is None
            else 255 - v.unknown[v0:v1, u0:u1]
        )
        return iou(outline, mask, keep, (u0, v0))

    def cost(p: np.ndarray) -> float:
        x, y, angle, top, depth = p
        if not 0 <= depth <= top:
            return 2.0
        f = Fit(x, y, angle, top - depth, top, 0.0)
        return 1 - sum(
            score(silhouette(f, kind.footprint, v.eye, plate_z, grid), v) for v in views
        ) / len(views)

    points = [np.array([f.x, f.y, f.angle, f.top, f.top - f.bottom]) for f in starts]
    walked = [descend(cost, p, np.array([16.0, 16.0, 0, 0, 0]), 16.0) for p in points]
    best = [
        p
        for top in levels
        for p, _ in sorted((w for w in walked if w[0][3] == top), key=lambda w: w[1])[
            :BEST_STARTS
        ]
    ]
    ranked = [descend(cost, p, np.array([4.0, 4.0, 0, 0, 0]), 2.0) for p in best]
    p, _ = min(ranked, key=lambda r: r[1])
    p, c = descend(cost, p, np.array([4.0, 4.0, 3.0, 0, 6.0]), 0.1)
    x, y, angle, top, depth = (float(v) for v in p)
    return Fit(x, y, fold_angle(angle, 180.0), top - depth, top, 1 - c)


def coverage(outline: np.ndarray, mask: np.ndarray, grid: Grid) -> float:
    """The share of a filled outline that a mask covers."""
    u0, v0, u1, v1 = window([outline], grid, 0.0)
    drawn = np.zeros((v1 - v0, u1 - u0), np.uint8)
    cv2.fillConvexPoly(drawn, np.round(outline - (u0, v0)).astype(np.int32), 255)
    area = cv2.countNonZero(drawn)
    return cv2.sumElems(cv2.min(drawn, mask[v0:v1, u0:u1]))[0] / 255 / area if area else 0.0


def one_view_fit(
    seed: np.ndarray,
    i: int,
    left: list[View],
    views: list[View],
    kind: BlockKind,
    cal: Calibration,
    grid: Grid,
    levels: list[float],
) -> Fit | None:
    """The brick view i sees alone: standing on the plate, or a tower top at one of `levels` on the stack spot, when
    the other view sees no other colour over it."""
    fits = [fit_brick(seed, left[i].eye, [left[i]], kind.colour, kind, cal, grid, [kind.height])]
    if cal.stack is not None:
        f = fit_brick(seed, left[i].eye, [left[i]], kind.colour, kind, cal, grid, levels[1:])
        if f is not None and math.dist((f.x, f.y), (cal.stack.x, cal.stack.y)) <= ON_SPOT_MM:
            fits.append(f)
    fits = [f for f in fits if f is not None and f.iou >= MIN_IOU and on_sheet(cal, f.x, f.y)]
    if not fits:
        return None
    f = max(fits, key=lambda f: f.iou)
    for j, other in enumerate(views):
        if j == i:
            continue
        outline = silhouette(f, kind.footprint, other.eye, cal.plate_z, grid)
        if any(coverage(outline, m, grid) > OTHER_COLOUR_SHARE for c, m in other.masks.items() if c != kind.colour):
            return None
    return f


def blobs(mask: np.ndarray, grid: Grid) -> list[np.ndarray]:
    contours, _ = cv2.findContours(
        (mask > 127).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    return [
        c.reshape(-1, 2)
        for c in contours
        if cv2.contourArea(c) >= MIN_BLOB_MM2 * grid.res**2
    ]


def erase(image: np.ndarray, outline: np.ndarray, value: int) -> None:
    pts = np.round(outline).astype(np.int32)
    cv2.fillPoly(image, [pts], value)
    cv2.polylines(image, [pts], True, value, 2 * ERASE_PX)


def find_kind(
    views: list[View],
    kind: BlockKind,
    cal: Calibration,
    grid: Grid,
    kinds: list[BlockKind] | None = None,
) -> list[Fit]:
    """Every brick of one kind: fits the largest blob left, then erases what it explains from every view.

    A brick only one of two views shows counts when `one_view_fit` places it at a level the cell allows."""
    left = [
        View(
            {kind.colour: v.masks[kind.colour].copy()},
            v.eye,
            np.zeros_like(v.masks[kind.colour]),
        )
        for v in views
    ]
    levels = tops(kind, kinds or [kind])
    fits = []
    while seeds := [
        (cv2.contourArea(b), i, b)
        for i, v in enumerate(left)
        for b in blobs(v.masks[kind.colour], grid)
    ]:
        _, i, blob = max(seeds, key=lambda s: s[0])
        if not reaches_sheet(blob, left[i].eye, cal, grid):
            erase(left[i].masks[kind.colour], blob, 0)
            continue
        f = fit_brick(blob, left[i].eye, left, kind.colour, kind, cal, grid, levels)
        if f is None and len(left) == 2:
            f = one_view_fit(blob, i, left, views, kind, cal, grid, levels)
            if f is not None and any(math.dist((f.x, f.y), (g.x, g.y)) < UNDER_MM for g in fits):
                f = None
        if (
            f is None
            or f.iou < MIN_IOU
            or not on_sheet(cal, f.x, f.y)
            or any(overlaps(f, g) for g in fits)
        ):
            erase(left[i].masks[kind.colour], blob, 0)
            continue
        fits.append(f)
        for v in left:
            outline = silhouette(f, kind.footprint, v.eye, cal.plate_z, grid)
            erase(v.masks[kind.colour], outline, 0)
            erase(v.unknown, outline, 255)
    return split_squares(fits, views, kind, cal.plate_z, grid)


def overlaps(f: Fit, g: Fit) -> bool:
    """Whether two fits would be bricks sharing space: tops at one level and centres closer than UNDER_MM."""
    return abs(f.top - g.top) < 1.0 and math.dist((f.x, f.y), (g.x, g.y)) < UNDER_MM


def reaches_sheet(blob: np.ndarray, eye: Vec, cal: Calibration, grid: Grid) -> bool:
    """Whether the brick a blob shows could stand on the sheet, at any height up to the tallest tower."""
    (cu, cv), _, _ = cv2.minAreaRect(blob.astype(np.float32))
    centre = tuple(grid.to_world(np.array([[cu, cv]]))[0])
    return any(
        on_sheet(cal, *lift(centre, eye, cal.plate_z, h))
        for h in np.linspace(0.0, TALLEST_MM, 9)
    )


def cover(
    fits: list[Fit], views: list[View], kind: BlockKind, plate_z: float, grid: Grid
) -> float:
    """How well the bricks' outlines together match the kind's colour, averaged over the views."""
    scores = []
    for v in views:
        outlines = [silhouette(f, kind.footprint, v.eye, plate_z, grid) for f in fits]
        u0, v0, u1, v1 = window(outlines, grid, 30.0)
        mask = v.masks[kind.colour][v0:v1, u0:u1]
        drawn = np.zeros_like(mask)
        for o in outlines:
            pts = np.round((o - (u0, v0)) * (1 << SHIFT)).astype(np.int32)
            cv2.fillConvexPoly(drawn, pts, 255, cv2.LINE_AA, SHIFT)
        scores.append(
            np.minimum(drawn, mask).sum(dtype=np.int64)
            / max(1, np.maximum(drawn, mask).sum(dtype=np.int64))
        )
    return float(np.mean(scores))


def other_split(f: Fit, g: Fit, kind: BlockKind) -> tuple[Fit, Fit] | None:
    """The other way to cut the square that two bricks side by side make, or None when they don't make one."""
    if abs(fold_angle(f.angle - g.angle, 180.0)) > 10.0 or abs(f.top - g.top) > 1.0:
        return None
    a = math.radians(f.angle)
    along = (math.cos(a), math.sin(a))
    dx, dy = g.x - f.x, g.y - f.y
    if (
        abs(dx * along[0] + dy * along[1]) > 15.0
        or abs(math.hypot(dx, dy) - kind.footprint[1]) > 12.0
    ):
        return None
    mx, my, half = (f.x + g.x) / 2, (f.y + g.y) / 2, kind.footprint[1] / 2
    turned = fold_angle(f.angle + 90.0, 180.0)
    return tuple(
        replace(f, x=mx + s * half * along[0], y=my + s * half * along[1], angle=turned)
        for s in (-1, 1)
    )


def split_squares(
    fits: list[Fit], views: list[View], kind: BlockKind, plate_z: float, grid: Grid
) -> list[Fit]:
    """Fits with each square of two bricks cut the way the colour shows best, or left out, with a warning, when both cuts fit as well."""
    out = list(fits)
    for i, f in enumerate(fits):
        for g in fits[i + 1 :]:
            alt = other_split(f, g, kind)
            if alt is None or f not in out or g not in out:
                continue
            now, then = (
                cover([f, g], views, kind, plate_z, grid),
                cover(list(alt), views, kind, plate_z, grid),
            )
            out.remove(f)
            out.remove(g)
            if abs(now - then) < SPLIT_MARGIN:
                print(
                    f"look: two {kind.colour} bricks side by side near ({(f.x + g.x) / 2:.0f}, {(f.y + g.y) / 2:.0f})"
                    " can be split either way, so neither is reported.",
                    file=sys.stderr,
                )
            else:
                out += [f, g] if now > then else list(alt)
    return out


def find_bricks(
    views: list[View], kinds: list[BlockKind], cal: Calibration, grid: Grid
) -> list[tuple[BlockKind, Fit]]:
    """Every brick in the views, with the lower bricks of a tower left out, and one kind at each place."""
    found = [(k, f) for k in kinds for f in find_kind(views, k, cal, grid, kinds)]

    def near(f: Fit, g: Fit) -> bool:
        return math.dist((g.x, g.y), (f.x, f.y)) < UNDER_MM

    on_top = [
        (k, f)
        for k, f in found
        if not any(g.top > f.top + 1.0 and near(f, g) for _, g in found)
    ]
    return [
        (k, f)
        for k, f in on_top
        if not any(j is not k and near(f, g) and g.iou > f.iou for j, g in on_top)
    ]


def make_vision(
    cal: Calibration, cameras: list[CameraSetup], kinds: dict[str, BlockKind]
) -> Vision:
    """The look function; it raises NoSheet for a frame that is missing or doesn't show the sheet."""
    missing = sorted({k.colour for k in kinds.values()} - set(BANDS))
    if missing:
        raise ValueError(f"no colour band for {', '.join(missing)}")
    by_colour = {k.colour: k for k in kinds.values()}
    shared = sorted(
        c
        for c in by_colour
        if len({kind_of(k.name) for k in kinds.values() if k.colour == c}) > 1
    )
    if shared:
        raise ValueError(
            f"more than one kind is {', '.join(shared)}, and colour is all that tells kinds apart"
        )
    grid = plate_grid(cal)
    bands = {c: BANDS[c] for c in by_colour}

    def look(frames: list[np.ndarray | None]) -> list[Block]:
        views = []
        for f, c in zip(frames, cameras, strict=True):
            v = None if f is None else view(f, c, cal, grid, bands)
            if v is None:
                raise NoSheet(f"{c.name} gave no picture of the sheet")
            views.append(v)
        return [
            Block(
                k.colour,
                kind_of(k.name),
                round(f.x, 2),
                round(f.y, 2),
                round(f.angle, 2),
                round(f.top, 2),
            )
            for k, f in find_bricks(views, list(by_colour.values()), cal, grid)
        ]

    return look
