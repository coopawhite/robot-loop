"""Sim frames made to look real without an image model: the render's sheet, bricks and arm pasted on a real frame, bricks recoloured to the real ones.

Variant b0 of the photoreal experiment; `photoreal_relabel --variant b0` calls it.
"""

from pathlib import Path

import cv2
import numpy as np

from robot_loop.adapters.robot.vision import (
    SHEET_H_MM,
    SHEET_W_MM,
    detect_markers,
    pixels_to_sheet,
)
from robot_loop.ports import NoSheet

SIZE = (1280, 720)
# HSV bands of the render's flat khaki and yellow, which the real bands miss.
SIM_BANDS = {
    "khaki": ((12, 30, 120), (22, 100, 225)),
    "yellow": ((20, 90, 150), (30, 210, 255)),
}


def sheet_poly(frame, margin=0.0):
    """The sheet's corners in pixels, grown by margin mm, or None when its markers aren't seen."""
    h = pixels_to_sheet(detect_markers(frame))
    if h is None:
        return None
    w, t = SHEET_W_MM + margin, SHEET_H_MM + margin
    c = np.array([[-margin, -margin], [w, -margin], [w, t], [-margin, t]], np.float64)
    return cv2.perspectiveTransform(c.reshape(-1, 1, 2), np.linalg.inv(h)).reshape(
        -1, 2
    )


def fill(shape, poly) -> np.ndarray:
    out = np.zeros(shape[:2], np.uint8)
    cv2.fillConvexPoly(out, np.round(poly).astype(np.int32), 255)
    return out


def keep_mask(f, margin=2.0, grow=3):
    """The sheet, the brick-coloured pixels and the arm's yellow and black, from the flat render."""
    poly = sheet_poly(f, margin)
    keep = np.zeros(f.shape[:2], np.uint8) if poly is None else fill(f.shape, poly)
    hsv = cv2.cvtColor(f, cv2.COLOR_BGR2HSV)
    for lo, hi in SIM_BANDS.values():
        keep |= cv2.inRange(hsv, lo, hi)
    keep |= cv2.inRange(hsv, (0, 60, 60), (179, 255, 255))
    keep |= cv2.inRange(hsv, (0, 0, 0), (179, 255, 90))
    keep = cv2.morphologyEx(keep, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    keep = cv2.morphologyEx(keep, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    return cv2.dilate(keep, np.ones((grow, grow), np.uint8))


def real_background(sim_up, real):
    """A real frame of the same camera, warped so its sheet lands on the render's sheet."""
    ps, pr = sheet_poly(sim_up), sheet_poly(real)
    if ps is None or pr is None:
        raise NoSheet("the render or the real frame shows no sheet")
    h = cv2.getPerspectiveTransform(pr.astype(np.float32), ps.astype(np.float32))
    return cv2.warpPerspective(real, h, SIZE, borderMode=cv2.BORDER_REFLECT)


def brick_stats(shots: list[Path]) -> dict:
    """Lab mean and spread of the real sheet's white and of the khaki and yellow bricks on it, split by k-means on S and V."""
    px, white = [], []
    for p in shots:
        f = cv2.resize(cv2.imread(str(p)), SIZE, interpolation=cv2.INTER_CUBIC)
        poly = sheet_poly(f)
        if poly is None:
            continue
        on = fill(f.shape, poly) > 0
        hsv, lab = (
            cv2.cvtColor(f, cv2.COLOR_BGR2HSV),
            cv2.cvtColor(f, cv2.COLOR_BGR2LAB),
        )
        m = on & (hsv[..., 1] > 50) & (hsv[..., 2] > 50)
        px.append(np.hstack([hsv[m], lab[m]]))
        white.append(lab[on & (hsv[..., 1] < 40) & (hsv[..., 2] > 120)])
    px, white = np.concatenate(px), np.concatenate(white)
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.5)
    _, label, c = cv2.kmeans(
        px[:, 1:3].astype(np.float32), 2, None, criteria, 5, cv2.KMEANS_PP_CENTERS
    )
    khaki = int(np.argmin(c[:, 0]))
    stats = {
        name: (px[label.ravel() == k, 3:].mean(0), px[label.ravel() == k, 3:].std(0))
        for name, k in (("khaki", khaki), ("yellow", 1 - khaki))
    }
    stats["sheet"] = (white.mean(0), white.std(0))
    return stats


def calibrate(img, sim_up, stats):
    """Each brick colour's pixels moved in Lab to the real bricks' mean and spread, and the sheet's white to the real white's mean."""
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32)
    hsv = cv2.cvtColor(sim_up, cv2.COLOR_BGR2HSV)
    bricks = np.zeros(hsv.shape[:2], bool)
    for c, (lo, hi) in SIM_BANDS.items():
        m = cv2.inRange(hsv, (lo[0], lo[1], 60), hi)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        core = cv2.erode(m, np.ones((5, 5), np.uint8)) > 0
        m = cv2.dilate(m, np.ones((3, 3), np.uint8)) > 0
        bricks |= m
        if core.sum() < 50:
            continue
        mu, sd = lab[core].mean(0), lab[core].std(0) + 1e-3
        lab[m] = (lab[m] - mu) * np.minimum(stats[c][1] / sd, 1.5) + stats[c][0]
    poly = sheet_poly(sim_up)
    if poly is not None:
        on = (fill(hsv.shape, poly) > 0) & ~bricks
        w = on & (hsv[..., 2] > 150) & (hsv[..., 1] < 40)
        lab[on] += stats["sheet"][0] - lab[w].mean(0)
    return cv2.cvtColor(np.clip(lab, 0, 255).astype(np.uint8), cv2.COLOR_LAB2BGR)


def b0(sim, real, stats):
    """A 640x360 render pasted, with a 1 px feather, over a real frame of its camera, then recoloured; 1280x720."""
    sim_up = cv2.resize(sim, SIZE, interpolation=cv2.INTER_CUBIC)
    keep = cv2.resize(keep_mask(sim), SIZE, interpolation=cv2.INTER_NEAREST)
    back = real_background(
        sim_up, cv2.resize(real, SIZE, interpolation=cv2.INTER_CUBIC)
    )
    alpha = cv2.GaussianBlur((keep > 127).astype(np.float32), (0, 0), 1.0)[..., None]
    out = (
        sim_up.astype(np.float32) * alpha + back.astype(np.float32) * (1 - alpha)
    ).astype(np.uint8)
    return calibrate(out, sim_up, stats)
