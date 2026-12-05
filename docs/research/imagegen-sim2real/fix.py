"""Brick colour fix: inside the render's brick masks, set each brick's hue, saturation and brightness inside the real vision bands, keeping the frame's shading."""

import glob
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from measure import SIM_BANDS

ROOT = "/private/tmp/claude-501/s/472834116084/scratchpad/sim_f24b_x/telemetry/raw/sim/2026-12-05"
FULL = (1280, 720)
# target hue, saturation range and brightness range inside vision.BANDS: khaki (10-24, 32-120, 80-175), yellow (12-21, 105-255, 140-255)
TARGET = {"khaki": (17, (55, 95), (95, 160)), "yellow": (17, (150, 235), (160, 245))}


def fix(img, sim_up, erode=1, feather=1.0):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV).astype(np.float32)
    out = hsv.copy()
    shsv = cv2.cvtColor(sim_up, cv2.COLOR_BGR2HSV)
    for c, (lo, hi) in SIM_BANDS.items():
        m = cv2.inRange(shsv, (lo[0], lo[1], 60), hi)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        if erode:
            m = cv2.erode(m, np.ones((2 * erode + 1,) * 2, np.uint8))
        on = m > 0
        if on.sum() < 50:
            continue
        h, (s0, s1), (v0, v1) = TARGET[c]
        new = hsv.copy()
        for ch, (a, b) in ((1, (s0, s1)), (2, (v0, v1))):
            x = hsv[..., ch]
            p5, p95 = np.percentile(x[on], (5, 95))
            new[..., ch] = np.clip(a + (x - p5) * (b - a) / max(p95 - p5, 1), a, b)
        new[..., 0] = h
        al = (
            cv2.GaussianBlur(on.astype(np.float32), (0, 0), feather)
            if feather
            else on.astype(np.float32)
        )[..., None]
        out = out * (1 - al) + new * al
    return cv2.cvtColor(np.clip(out, 0, 255).astype(np.uint8), cv2.COLOR_HSV2BGR)


if __name__ == "__main__":
    src, out, root = (
        sys.argv[1],
        sys.argv[2],
        sys.argv[3] if len(sys.argv) > 3 else ROOT,
    )
    for d in sorted(glob.glob(src + "/*/")):
        eid = os.path.basename(d.rstrip("/"))
        for p in glob.glob(d + "*.png"):
            name = os.path.basename(p)
            when, cam = name[:-4].split("-")
            sim = cv2.resize(
                cv2.imread(f"{root}/{eid}/images/{when}-{cam}.jpg"),
                FULL,
                interpolation=cv2.INTER_CUBIC,
            )
            os.makedirs(f"{out}/{eid}", exist_ok=True)
            cv2.imwrite(
                f"{out}/{eid}/{name}", fix(cv2.resize(cv2.imread(p), FULL), sim)
            )
