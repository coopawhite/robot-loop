"""Colour and lighting statistics of image sets: Lab mean and spread, colourfulness, and sharpness, at 640x360."""

import glob
import statistics as st
import sys

import cv2
import numpy as np


def one(p):
    f = cv2.resize(cv2.imread(p), (640, 360), interpolation=cv2.INTER_AREA)
    lab = cv2.cvtColor(f, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(float)
    b, g, r = [f[:, :, i].astype(float) for i in range(3)]
    rg, yb = r - g, 0.5 * (r + g) - b
    colourful = np.hypot(rg.std(), yb.std()) + 0.3 * np.hypot(rg.mean(), yb.mean())
    sharp = cv2.Laplacian(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var()
    return [
        lab[:, 0].mean(),
        lab[:, 0].std(),
        lab[:, 1].mean() - 128,
        lab[:, 2].mean() - 128,
        colourful,
        sharp,
    ]


for name, pattern in zip(sys.argv[1::2], sys.argv[2::2]):
    rows = [one(p) for p in sorted(glob.glob(pattern))]
    m = [round(st.median(c), 1) for c in zip(*rows)]
    print(
        f"{name}: n={len(rows)} L={m[0]} Lstd={m[1]} a={m[2]} b={m[3]} colourfulness={m[4]} sharpness={m[5]}"
    )
