"""Frames for relabelling: before = AI frame registered to the render and band-fixed; after = the render band-fixed (no AI)."""

import os
import sys
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from edges import FULL, register
from fix import fix

SRC, AI, OUT = sys.argv[1], sys.argv[2], sys.argv[3]


def registered(img, sim):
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
    return res.astype(np.uint8)


def one(eid):
    o = f"{OUT}/{eid}"
    if os.path.exists(f"{o}/after-cam_b.png"):
        return 0
    if not all(
        os.path.exists(f"{AI}/{eid}/before-{c}.png") for c in ("cam_a", "cam_b")
    ):
        return 0
    os.makedirs(o, exist_ok=True)
    for cam in ("cam_a", "cam_b"):
        for when in ("before", "after"):
            sim = cv2.resize(
                cv2.imread(f"{SRC}/{eid}/images/{when}-{cam}.jpg"),
                FULL,
                interpolation=cv2.INTER_CUBIC,
            )
            img = (
                registered(
                    cv2.resize(cv2.imread(f"{AI}/{eid}/before-{cam}.png"), FULL), sim
                )
                if when == "before"
                else sim
            )
            cv2.imwrite(f"{o}/{when}-{cam}.png", fix(img, sim))
    return 1


if __name__ == "__main__":
    ids = sorted(os.listdir(SRC))
    with ProcessPoolExecutor(6) as ex:
        print("built", sum(ex.map(one, ids)))
