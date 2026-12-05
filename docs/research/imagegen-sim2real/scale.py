"""Fits translated (1280x720) marker corners to raw (640x360) ones: scale, offset and residual, per frame."""

import glob
import os
import statistics as st
import sys

import cv2
import numpy as np

from robot_loop.adapters.robot.vision import detect_markers

root = "/private/tmp/claude-501/s/472834116084/scratchpad/sim_f24b_x/telemetry/raw/sim/2026-12-05"
rows = []
for d in sorted(glob.glob(sys.argv[1] + "/*/")):
    ep = glob.glob(f"{root}/{os.path.basename(d.rstrip('/'))}*")[0]
    for cam in ("cam_a", "cam_b"):
        t = cv2.imread(f"{d}before-{cam}.png")
        if t is None:
            continue
        mr = {
            i: c
            for i, c in detect_markers(
                cv2.resize(
                    cv2.imread(f"{ep}/images/before-{cam}.jpg"),
                    (1280, 720),
                    interpolation=cv2.INTER_CUBIC,
                )
            ).items()
            if i < 24
        }
        mt = {i: c for i, c in detect_markers(t).items() if i < 24}
        ids = sorted(set(mr) & set(mt))
        if len(ids) < 4:
            continue
        a = np.concatenate([mr[i] for i in ids])
        b = np.concatenate([mt[i] for i in ids])
        m, _ = cv2.estimateAffinePartial2D(a, b, method=cv2.LMEDS)
        s = float(np.hypot(m[0, 0], m[1, 0]))
        res = np.linalg.norm(a @ m[:, :2].T + m[:, 2] - b, axis=1)
        rows.append((s, m[0, 2], m[1, 2], float(np.median(res))))
s, tx, ty, r = zip(*rows)
print(
    f"{sys.argv[1].split('/')[-1]}: frames {len(rows)}, scale vs exact 2x median {st.median(s):.4f} (range {min(s):.4f}-{max(s):.4f}), offset px median ({st.median(tx):.1f}, {st.median(ty):.1f}) max |{max(map(abs, tx)):.1f}|,|{max(map(abs, ty)):.1f}|, residual after fit median {st.median(r):.2f} px at 1280"
)
