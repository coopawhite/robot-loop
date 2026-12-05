"""Signed error vs truth per kind (mean dx, dy, median and p90 distance, found, extra) for raw renders and translated sets."""

import glob
import json
import math
import os
import statistics as st
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))
from measure import *

root = "/private/tmp/claude-501/s/472834116084/scratchpad/sim_f24b_x/telemetry/raw/sim/2026-12-05"


def row(name, frames_of, look, ids):
    acc = {}
    extra = 0
    n = 0
    for eid in ids:
        e = json.loads(Path(f"{root}/{eid}/episode.json").read_text())
        tr = visible(e["truth"])
        seen = run_look(look, frames_of(eid))
        if seen is None:
            continue
        if os.environ.get("CONSIST") and look is REAL_LOOK:
            ref = (
                run_look(
                    SIM_LOOK,
                    [
                        full(f"{root}/{eid}/images/before-{c}.jpg")
                        for c in ("cam_a", "cam_b")
                    ],
                )
                or []
            )

            def bad(b, ref=ref):
                near = [
                    r
                    for r in ref
                    if r.kind == b.kind and math.dist((r.x, r.y), (b.x, b.y)) <= 40
                ]
                return bool(near) and min(
                    math.dist((r.x, r.y), (b.x, b.y)) + 1000 * (r.top != b.top)
                    for r in near
                ) > float(os.environ["CONSIST"])

            seen = [b for b in seen if not bad(b)]
        s, ex = perception.match(tr, seen, 40)
        extra += len(ex)
        n += 1
        for x in s:
            a = acc.setdefault(x.truth.kind[:5], {"dx": [], "dy": [], "d": [], "n": 0})
            a["n"] += 1
            if x.seen:
                a["dx"].append(x.seen.x - x.truth.x)
                a["dy"].append(x.seen.y - x.truth.y)
                a["d"].append(math.dist((x.seen.x, x.seen.y), (x.truth.x, x.truth.y)))
    out = {"set": name, "episodes": n, "extra": extra}
    for k, a in acc.items():
        q = sorted(a["d"])
        out[k] = (
            f"{len(q)}/{a['n']} bias ({st.mean(a['dx']):+.1f},{st.mean(a['dy']):+.1f}) med {st.median(q):.2f} p90 {q[int(0.9 * (len(q) - 1))]:.2f}"
        )
    print(json.dumps(out), flush=True)


sets = sys.argv[1:]
ids = sorted(os.path.basename(d.rstrip("/")) for d in glob.glob(sets[0] + "/*/"))
row(
    "raw (sim bands)",
    lambda eid: [
        full(f"{root}/{eid}/images/before-{c}.jpg") for c in ("cam_a", "cam_b")
    ],
    SIM_LOOK,
    ids,
)
for s in sets:
    have = [
        i
        for i in ids
        if all(os.path.exists(f"{s}/{i}/before-{c}.png") for c in ("cam_a", "cam_b"))
    ]
    row(
        s.split("/")[-1],
        lambda eid, s=s: [
            full(f"{s}/{eid}/before-{c}.png") for c in ("cam_a", "cam_b")
        ],
        REAL_LOOK,
        have,
    )
