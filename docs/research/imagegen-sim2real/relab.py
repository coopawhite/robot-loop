"""Relabels sim bundles from processed frames with B's relabel, dropping translated bricks the raw render's look contradicts (level, or >4 mm)."""

import json
import math
import os
import shutil
import sys
from collections import defaultdict
from pathlib import Path
from statistics import median

import cv2

sys.path.insert(0, os.path.dirname(__file__))
from measure import REAL_LOOK, SIM_LOOK, run_look

from robot_loop.adapters import block_file
from robot_loop.domain import log
from robot_loop.domain.learn import picked_truth
from robot_loop.domain.sim2real import relabel
from robot_loop.domain.stack import body_height

SRC, FR, OUT, TOL = (
    Path(sys.argv[1]),
    Path(sys.argv[2]),
    Path(sys.argv[3]),
    float(sys.argv[4]) if len(sys.argv) > 4 else 4.0,
)
kinds = block_file.load()
FULL = (1920, 1080)


def load(p):
    return cv2.resize(cv2.imread(str(p)), FULL, interpolation=cv2.INTER_CUBIC)


def consistent(seen, ref):
    def bad(b):
        near = [
            r
            for r in ref
            if r.kind == b.kind and math.dist((r.x, r.y), (b.x, b.y)) <= 40
        ]
        return (
            bool(near)
            and min(
                math.dist((r.x, r.y), (b.x, b.y)) + 1000 * (r.top != b.top)
                for r in near
            )
            > TOL
        )

    return [b for b in seen if not bad(b)]


skipped, errs, n, same = defaultdict(int), defaultdict(lambda: ([], [])), 0, 0
SHARD, SHARDS = (int(x) for x in os.environ.get("SHARD", "0/1").split("/"))
for d in sorted(SRC.iterdir())[SHARD::SHARDS]:
    if not (FR / d.name / "after-cam_b.png").exists():
        skipped["no frames"] += 1
        continue
    ep = log.from_line((d / "episode.json").read_text())
    if (OUT / "raw" / ep.source / ep.time[:10] / ep.id / "episode.json").exists():
        skipped["done"] += 1
        continue
    looks = {}
    for when in ("before", "after"):
        seen = run_look(
            REAL_LOOK,
            [load(FR / d.name / f"{when}-{c}.png") for c in ("cam_a", "cam_b")],
        )
        ref = (
            run_look(
                SIM_LOOK,
                [load(d / "images" / f"{when}-{c}.jpg") for c in ("cam_a", "cam_b")],
            )
            or []
        )
        looks[when] = None if seen is None else consistent(seen, ref)
    if looks["before"] is None or looks["after"] is None:
        skipped["no sheet"] += 1
        continue
    new = relabel(
        ep,
        looks["before"],
        looks["after"],
        body_height(ep.block.kind, kinds),
        f"sim-imagegen-{ep.batch_id}",
    )
    if new is None:
        skipped["picked brick not seen"] += 1
        continue
    t = picked_truth(ep)
    if t is not None:
        for i, b in enumerate((ep.block, new.block)):
            errs[ep.block.kind][i].append(math.dist((b.x, b.y), (t["x"], t["y"])))
    n += 1
    same += new.outcome == ep.outcome
    copy = OUT / "raw" / ep.source / ep.time[:10] / ep.id
    shutil.copytree(d, copy, dirs_exist_ok=True)
    (copy / "episode.json").write_text(log.to_line(new))
    m = copy / "manifest.json"
    if m.exists():
        m.write_text(
            json.dumps({**json.loads(m.read_text()), "batch_id": new.batch_id})
        )
print(f"{n} relabelled, {dict(skipped)} skipped, {same} kept their outcome")
for k, (a, b) in sorted(errs.items()):
    print(
        f"{k}: picked brick from truth, median {median(a):.2f} mm as the sim saw it, {median(b):.2f} mm as look saw it, n={len(b)}"
    )
