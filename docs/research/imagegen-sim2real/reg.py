"""Approach 4: moves each brick in an AI frame back onto the sim's brick by its edge registration, then recolours (tight)."""

import glob
import os
import pickle
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import post
from edges import FULL, ROOT, register

src, out, colour = sys.argv[1], sys.argv[2], sys.argv[3] == "cal"
stats = pickle.loads(
    Path("/private/tmp/claude-501/s/472834116084/scratchpad/ig/cstats.pkl").read_bytes()
)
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
        img = cv2.resize(cv2.imread(p), FULL)
        res = img.astype(np.float32)
        for (dx, dy), _, b in register(sim, img):
            if dx == 0 and dy == 0:
                continue
            moved = cv2.warpAffine(
                img,
                np.float32([[1, 0, -dx], [0, 1, -dy]]),
                FULL,
                borderMode=cv2.BORDER_REFLECT,
            ).astype(np.float32)
            a = cv2.GaussianBlur(
                cv2.dilate(
                    b, np.ones((2 * max(abs(dx), abs(dy)) + 7,) * 2, np.uint8)
                ).astype(np.float32)
                / 255,
                (0, 0),
                1.5,
            )[..., None]
            res = res * (1 - a) + moved * a
        res = res.astype(np.uint8)
        if colour:
            res = post.calibrate_tight(res, sim, stats)
        os.makedirs(f"{out}/{eid}", exist_ok=True)
        cv2.imwrite(f"{out}/{eid}/before-{cam}.png", res)
