"""The vision's own jitter: look on a raw render against look on the same render with mild noise, blur and light change."""

import glob
import json
import os
import statistics as st
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from measure import *

rng = np.random.default_rng(0)
sh = []
lost = added = 0
for ep in sorted(
    glob.glob(
        "/private/tmp/claude-501/s/472834116084/scratchpad/sim_f24b_x/telemetry/raw/sim/2026-12-05/*/"
    )
)[: int(sys.argv[1])]:
    raw = [full(f"{ep}images/before-{c}.jpg") for c in ("cam_a", "cam_b")]
    pert = [
        np.clip(f.astype(float) + rng.normal(0, 2, f.shape), 0, 255).astype(np.uint8)
        for f in raw
    ]
    r = shift(run_look(SIM_LOOK, raw), run_look(SIM_LOOK, pert))
    if r:
        sh += r["shift"]
        lost += r["lost"]
        added += r["added"]
print(
    json.dumps(
        {
            "n": len(sh),
            "shift_med": round(st.median(sh), 2),
            "p90": round(sorted(sh)[int(0.9 * (len(sh) - 1))], 2),
            "gt2": sum(s > 2 for s in sh),
            "lost": lost,
            "added": added,
        }
    )
)
