"""Post-processes AI frames: cal (Lab colour fix), paste (sim sheet and bricks pasted back, then cal)."""

import glob
import os
import pickle
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(
    0,
    "/private/tmp/claude-501/s/472834116084/scratchpad/imggen-c/docs/research/imagegen-sim2real",
)
import fallback as fb

ROOT = fb.ROOT
cache = "/private/tmp/claude-501/s/472834116084/scratchpad/ig/cstats.pkl"
if os.path.exists(cache):
    stats = pickle.loads(Path(cache).read_bytes())
else:
    stats = fb.brick_stats("/private/tmp/claude-501/s/472834116084/scratchpad/c-real")
    Path(cache).write_bytes(pickle.dumps(stats))


def calibrate_tight(img, sim_up, stats, erode=1, feather=1.0):
    """calibrate() without the dilated fringe: the Lab move applies inside each brick mask, eroded, with a feathered edge."""
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32)
    out = lab.copy()
    hsv = cv2.cvtColor(sim_up, cv2.COLOR_BGR2HSV)
    bricks = np.zeros(hsv.shape[:2], bool)
    for c, (lo, hi) in fb.SIM_BANDS.items():
        m = cv2.inRange(hsv, (lo[0], lo[1], 60), hi)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        if erode:
            m = cv2.erode(m, np.ones((2 * erode + 1, 2 * erode + 1), np.uint8))
        core = cv2.erode(m, np.ones((5, 5), np.uint8)) > 0
        bricks |= m > 0
        if core.sum() < 50:
            continue
        mu, sd = lab[core].mean(0), lab[core].std(0) + 1e-3
        moved = (lab - mu) * np.minimum(stats[c][1] / sd, 1.5) + stats[c][0]
        a = (
            cv2.GaussianBlur((m > 0).astype(np.float32), (0, 0), feather)[..., None]
            if feather
            else (m > 0)[..., None].astype(np.float32)
        )
        out = out * (1 - a) + moved * a
    poly = fb.sheet_poly(sim_up, 0.0)
    if poly is not None:
        on = np.zeros(hsv.shape[:2], np.uint8)
        cv2.fillConvexPoly(on, np.round(poly).astype(np.int32), 255)
        w = (
            (on > 0)
            & ~cv2.dilate(bricks.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(
                bool
            )
            & (hsv[..., 2] > 150)
            & (hsv[..., 1] < 40)
        )
        out[w] += stats["sheet"][0] - lab[w].mean(0)
    return cv2.cvtColor(np.clip(out, 0, 255).astype(np.uint8), cv2.COLOR_LAB2BGR)


if __name__ == "__main__":
    way, src, out = sys.argv[1], sys.argv[2], sys.argv[3]
    for d in sorted(glob.glob(src + "/*/")):
        eid = os.path.basename(d.rstrip("/"))
        for cam in fb.CAMS:
            ai = cv2.imread(f"{d}before-{cam}.png")
            if ai is None:
                continue
            sim = cv2.imread(f"{ROOT}/{eid}/images/before-{cam}.jpg")
            sim_up = cv2.resize(sim, fb.FULL, interpolation=cv2.INTER_CUBIC)
            ai = cv2.resize(ai, fb.FULL)
            if way.startswith("recolour"):
                ai = sim_up
            if way.startswith("paste"):
                keep = fb.keep_mask(sim_up)
                ai = fb.compose(sim_up, ai, ai, keep)
            res = (
                calibrate_tight(ai, sim_up, stats)
                if way.endswith("tight")
                else fb.calibrate(ai, sim_up, stats)
            )
            os.makedirs(f"{out}/{eid}", exist_ok=True)
            cv2.imwrite(f"{out}/{eid}/before-{cam}.png", res)
