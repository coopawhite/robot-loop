"""Geometry by edges: each sim brick's outline registered to the translated frame's edges by chamfer, as a shift in sheet mm."""

import glob
import json
import os
import statistics as st
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from silh import FULL, ROOT, bricks

from robot_loop.adapters.robot.vision import (
    SHEET_H_MM,
    SHEET_W_MM,
    detect_markers,
    pixels_to_sheet,
)


def edge(img):
    g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (3, 3), 0)
    return cv2.Canny(g, 30, 90)


def register(sim, img, r=8):
    """[(shift_px (dx, dy), mm, brick centroid px)] per sim brick: the translation of its outline that lies best on img's edges."""
    h = pixels_to_sheet(detect_markers(sim))
    if h is None:
        return []
    sheet = np.zeros(sim.shape[:2], np.uint8)
    c = np.array(
        [[0, 0], [SHEET_W_MM, 0], [SHEET_W_MM, SHEET_H_MM], [0, SHEET_H_MM]], float
    )
    cv2.fillConvexPoly(
        sheet,
        np.round(
            cv2.perspectiveTransform(c.reshape(-1, 1, 2), np.linalg.inv(h)).reshape(
                -1, 2
            )
        ).astype(np.int32),
        255,
    )
    dist = cv2.distanceTransform(255 - edge(img), cv2.DIST_L2, 3)
    se = edge(sim)
    out = []
    for b in bricks(sim, sheet):
        band = cv2.dilate(b, np.ones((5, 5), np.uint8)) & ~cv2.erode(
            b, np.ones((5, 5), np.uint8)
        )
        ys, xs = np.nonzero(se & band)
        if len(xs) < 30:
            continue
        best = None
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                x, y = (
                    np.clip(xs + dx, 0, FULL[0] - 1),
                    np.clip(ys + dy, 0, FULL[1] - 1),
                )
                s = np.minimum(dist[y, x], 6).mean()
                if best is None or s < best[0]:
                    best = (s, dx, dy)
        _, dx, dy = best
        m = cv2.moments(b)
        p = np.array([[[m["m10"] / m["m00"], m["m01"] / m["m00"]]]])
        a = cv2.perspectiveTransform(p, h)[0, 0]
        q = cv2.perspectiveTransform(p + [[[dx, dy]]], h)[0, 0]
        out.append(((dx, dy), float(np.hypot(*(q - a))), b))
    return out


if __name__ == "__main__":
    for src in sys.argv[1:]:
        mm, px = [], []
        for d in sorted(glob.glob(src + "/*/")):
            eid = os.path.basename(d.rstrip("/"))
            for cam in ("cam_a", "cam_b"):
                p = f"{d}before-{cam}.png"
                if not os.path.exists(p):
                    continue
                sim = cv2.resize(
                    cv2.imread(f"{ROOT}/{eid}/images/before-{cam}.jpg"),
                    FULL,
                    interpolation=cv2.INTER_CUBIC,
                )
                for (dx, dy), v, _ in register(sim, cv2.resize(cv2.imread(p), FULL)):
                    mm.append(v)
                    px.append(float(np.hypot(dx, dy)))
        q = sorted(mm)
        print(
            json.dumps(
                {
                    "src": src.split("/")[-1],
                    "bricks": len(q),
                    "median_mm": round(st.median(q), 2),
                    "p90_mm": round(q[int(0.9 * (len(q) - 1))], 2),
                    "zero_px": sum(x == 0 for x in px),
                    "gt1mm": sum(x > 1 for x in q),
                    "gt2mm": sum(x > 2 for x in q),
                }
            )
        )
