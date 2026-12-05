"""Fidelity of translated sim frames: markers, camera pose and bricks, against the raw render and the truth."""

import glob
import json
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

from robot_loop.adapters import block_file
from robot_loop.adapters.robot import calibration, cameras, vision
from robot_loop.adapters.robot.vision import detect_markers, make_vision
from robot_loop.domain import perception
from robot_loop.domain.model import Block
from robot_loop.ports import NoSheet

SIM_BANDS = {
    "khaki": ((12, 30, 120), (22, 100, 225)),
    "yellow": ((20, 90, 150), (30, 210, 255)),
}
CAL = calibration.load("calibration/robot.json")
SETUPS = [cameras.load(cameras.path_for(n)) for n in ("cam_a", "cam_b")]
KINDS = block_file.load()
REAL_LOOK = make_vision(CAL, SETUPS, KINDS)
_real = dict(vision.BANDS)
boxes = isinstance(_real["yellow"][0][0], tuple)
vision.BANDS.clear()
vision.BANDS.update({k: (v,) if boxes else v for k, v in SIM_BANDS.items()})
SIM_LOOK = make_vision(CAL, SETUPS, KINDS)
vision.BANDS.clear()
vision.BANDS.update(_real)
FULL = (1920, 1080)
REAL = "/private/tmp/claude-501/s/472834116084/scratchpad/ig/real"


def full(p):
    f = cv2.imread(p)
    return None if f is None else cv2.resize(f, FULL, interpolation=cv2.INTER_CUBIC)


def visible(truth):
    tr = [Block(**b) for b in truth.values()]
    return [
        b
        for b in tr
        if not any(
            o.top > b.top and math.dist((o.x, o.y), (b.x, b.y)) <= 32 for o in tr
        )
    ]


def markers(f):
    return {i: c for i, c in detect_markers(f).items() if 0 <= i < 24}


def run_look(look, frames):
    try:
        seen = look(frames)
    except NoSheet:
        return None
    if os.environ.get("DROP_OFF"):  # drops bricks found off the sheet
        seen = [b for b in seen if vision.on_sheet(CAL, b.x, b.y)]
    return seen


def pose(f, s):
    try:
        fitted, err = cameras.fit_pose(f, s, CAL)
        return fitted.pose, err
    except ValueError:
        return None, None


def blocks_cmp(truth, seen):
    if seen is None:
        return None
    s, extra = perception.match(truth, seen, 40)
    return {
        "found": sum(x.seen is not None for x in s),
        "n": len(truth),
        "extra": len(extra),
        "err": [
            round(math.dist((x.truth.x, x.truth.y), (x.seen.x, x.seen.y)), 2)
            for x in s
            if x.seen
        ],
        "kinds": [x.truth.kind for x in s if x.seen],
    }


def shift(a, b):
    """Per-block xy shift between two sightings lists, matched by kind within 40 mm; plus lost and added."""
    if a is None or b is None:
        return None
    s, extra = perception.match(a, b, 40)
    return {
        "shift": [
            round(math.dist((x.truth.x, x.truth.y), (x.seen.x, x.seen.y)), 2)
            for x in s
            if x.seen
        ],
        "lost": sum(x.seen is None for x in s),
        "added": len(extra),
    }


def measure(ep_dir, tr_dir, when="before"):
    e = json.loads(Path(f"{ep_dir}/episode.json").read_text())
    raw = [full(f"{ep_dir}/images/{when}-{c}.jpg") for c in ("cam_a", "cam_b")]
    tr = [full(f"{tr_dir}/{when}-{c}.png") for c in ("cam_a", "cam_b")]
    out = {"id": e["id"], "cams": {}}
    for c, r, t, s in zip(("cam_a", "cam_b"), raw, tr, SETUPS):
        if t is None:
            continue
        mr, mt = markers(r), markers(t)
        common = sorted(set(mr) & set(mt))
        px = [float(np.linalg.norm(mr[i] - mt[i], axis=1).mean()) for i in common]
        pr, er = pose(r, s)
        pt, et = pose(t, s)
        hr = vision.pixels_to_sheet(mr)
        bad = 0
        if hr is not None:
            hinv = np.linalg.inv(hr)
            for i in set(mt) - set(mr):
                want = cv2.perspectiveTransform(
                    vision.marker_corners(i).reshape(-1, 1, 2), hinv
                ).reshape(-1, 2)
                bad += float(np.linalg.norm(want - mt[i], axis=1).mean()) > 10
        out["cams"][c] = {
            "invented_ids": bad,
            "raw_ids": len(mr),
            "tr_ids": len(mt),
            "lost_ids": len(set(mr) - set(mt)),
            "new_ids": len(set(mt) - set(mr)),
            "corner_px_1080": round(float(np.median(px)), 2) if px else None,
            "pose_mm": round(math.dist(pr.position, pt.position), 1)
            if pr and pt
            else None,
            "look_at_mm": round(math.dist(pr.look_at, pt.look_at), 1)
            if pr and pt
            else None,
            "fit_px_raw": round(er, 2) if er else None,
            "fit_px_tr": round(et, 2) if et else None,
        }
    truth = visible(e["truth"]) if e.get("truth") else []
    sr = run_look(SIM_LOOK, raw)
    st = run_look(REAL_LOOK, tr) if all(x is not None for x in tr) else None
    refs = os.environ.get("REFS", "0758ed85,08becc02").split(",")
    out["ref_match"] = []
    for r in refs:
        rl = run_look(
            REAL_LOOK, [full(f"{REAL}/{r}/{c}.jpg") for c in ("cam_a", "cam_b")]
        )
        out["ref_match"].append(shift(rl, st))
    out["raw"] = blocks_cmp(truth, sr)
    out["tr"] = blocks_cmp(truth, st)
    out["raw_to_tr"] = shift(sr, st)
    return out


if __name__ == "__main__":
    tr_root = sys.argv[1]
    root = "/private/tmp/claude-501/s/472834116084/scratchpad/sim_f24b_x/telemetry/raw/sim/2026-12-05"
    for d in sorted(glob.glob(tr_root + "/*/")):
        ep = glob.glob(f"{root}/{os.path.basename(d.rstrip('/'))}*")[0]
        print(json.dumps(measure(ep, d.rstrip("/"))), flush=True)
