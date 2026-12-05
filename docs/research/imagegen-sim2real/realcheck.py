"""look on real 640x360 bundle frames (upscaled) against the arm's own full-size look in the bundle."""

import glob
import json
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))
from measure import *

tot = {"n": 0, "found": 0, "extra": 0, "fail": 0, "err": []}
for d in sorted(glob.glob(REAL + "/*/episode.json")):
    e = json.loads(Path(d).read_text())
    d = os.path.dirname(d)
    seen = run_look(REAL_LOOK, [full(f"{d}/{c}.jpg") for c in ("cam_a", "cam_b")])
    logged = [
        Block(**{k: b[k] for k in ("colour", "kind", "x", "y", "angle", "top")})
        for b in e["seen"]
    ]
    if seen is None:
        tot["fail"] += 1
        continue
    s, ex = perception.match(logged, seen, 40)
    tot["n"] += len(logged)
    tot["found"] += sum(x.seen is not None for x in s)
    tot["extra"] += len(ex)
    tot["err"] += [
        math.dist((x.truth.x, x.truth.y), (x.seen.x, x.seen.y)) for x in s if x.seen
    ]
import statistics as st

print(
    {k: v for k, v in tot.items() if k != "err"},
    "median vs full-size look",
    round(st.median(tot["err"]), 2),
)
