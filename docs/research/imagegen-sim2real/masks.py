"""Edit masks for sim frames: opaque over the marker sheet and every brick-coloured pixel, transparent elsewhere."""

import glob
import os
import sys

import cv2
import numpy as np

from robot_loop.adapters.robot.vision import (
    SHEET_H_MM,
    SHEET_W_MM,
    detect_markers,
    pixels_to_sheet,
)

sys.path.insert(0, os.path.dirname(__file__))
from measure import SIM_BANDS

root = "/private/tmp/claude-501/s/472834116084/scratchpad/sim_f24b_x/telemetry/raw/sim/2026-12-05"
out = sys.argv[1]
for i in sys.argv[2].split(","):
    ep = glob.glob(f"{root}/{i}*")[0]
    for cam in ("cam_a", "cam_b"):
        f = cv2.imread(f"{ep}/images/before-{cam}.jpg")
        keep = np.zeros(f.shape[:2], np.uint8)
        h = pixels_to_sheet(detect_markers(f))
        if h is not None:
            m = 8.0
            corners = np.array(
                [
                    [-m, -m],
                    [SHEET_W_MM + m, -m],
                    [SHEET_W_MM + m, SHEET_H_MM + m],
                    [-m, SHEET_H_MM + m],
                ],
                np.float64,
            )
            px = cv2.perspectiveTransform(
                corners.reshape(-1, 1, 2), np.linalg.inv(h)
            ).reshape(-1, 2)
            cv2.fillConvexPoly(keep, np.round(px).astype(np.int32), 255)
        hsv = cv2.cvtColor(f, cv2.COLOR_BGR2HSV)
        for lo, hi in SIM_BANDS.values():
            keep |= cv2.inRange(hsv, lo, hi)
        keep = cv2.dilate(keep, np.ones((9, 9), np.uint8))
        rgba = np.dstack([f[:, :, ::-1], keep])
        d = os.path.join(out, os.path.basename(ep))
        os.makedirs(d, exist_ok=True)
        cv2.imwrite(f"{d}/{cam}.png", cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGRA))
