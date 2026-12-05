"""Copies sim bundles with the picked brick, what was seen afterwards and the outcome taken from `look` on other frames.

uv run python -m robot_loop.cmd.photoreal_relabel BUNDLES --out DIR [--frames DIR | --variant b0 --refs DIR... --real DIR] [--batch sim-photoreal]
"""

import argparse
import json
import math
import shutil
from collections import defaultdict
from pathlib import Path
from statistics import median

import cv2

from robot_loop.adapters import block_file, composite
from robot_loop.adapters.robot import calibration, cameras
from robot_loop.adapters.robot.vision import make_vision
from robot_loop.domain import log
from robot_loop.domain.learn import picked_truth
from robot_loop.domain.sim2real import relabel
from robot_loop.domain.stack import body_height
from robot_loop.ports import NoSheet


def frame(f, setup):
    """A picture at its camera file's size; the translated and bundle frames keep the camera's aspect."""
    if f is None:
        return None
    if abs(f.shape[1] * setup.height - f.shape[0] * setup.width) > f.shape[0]:
        raise ValueError(
            f"a {f.shape[1]}x{f.shape[0]} frame is not the shape of {setup.name}'s {setup.width}x{setup.height}"
        )
    return cv2.resize(f, (setup.width, setup.height), interpolation=cv2.INTER_CUBIC)


def picture(path: Path, ref: Path | None, cam: str, stats):
    """The frame at path, or with a real ref, the b0 composite of it."""
    f = cv2.imread(str(path))
    return (
        f
        if ref is None
        else composite.b0(f, cv2.imread(str(ref / f"{cam}.jpg")), stats)
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "bundles",
        type=Path,
        help="a folder holding sim bundles, each an episode.json beside images/",
    )
    ap.add_argument(
        "--out",
        type=Path,
        required=True,
        help="writes OUT/raw/sim/DATE/ID/, for train --from local --root OUT",
    )
    ap.add_argument(
        "--frames",
        type=Path,
        help="FRAMES/ID/WHEN-CAM.png; by default each bundle's own images/WHEN-CAM.jpg",
    )
    ap.add_argument(
        "--batch", default="sim-photoreal", help="prefixed to each copy's batch id"
    )
    ap.add_argument(
        "--variant",
        choices=("b0",),
        help="b0 builds each frame from the bundle's render pasted on a --refs frame, recoloured to the --real bricks",
    )
    ap.add_argument(
        "--refs",
        type=Path,
        nargs="+",
        help="real shot folders with cam_a.jpg and cam_b.jpg",
    )
    ap.add_argument(
        "--real",
        type=Path,
        help="a folder of real shot folders to take the bricks' colours from",
    )
    ap.add_argument("--calibration", type=Path, default=Path("calibration/robot.json"))
    a = ap.parse_args()

    setups = [cameras.load(cameras.path_for(n)) for n in ("cam_a", "cam_b")]
    kinds = block_file.load()
    look = make_vision(calibration.load(a.calibration), setups, kinds)
    stats = (
        composite.brick_stats(sorted(a.real.glob("*/cam_*.jpg"))) if a.variant else None
    )
    errors, same, skipped = defaultdict(lambda: ([], [])), [0, 0], defaultdict(int)
    for n, path in enumerate(sorted(a.bundles.rglob("episode.json"))):
        folder = path.parent
        ep = log.from_line(path.read_text())
        pictures = {
            (when, s.name): a.frames / ep.id / f"{when}-{s.name}.png"
            if a.frames
            else folder / "images" / f"{when}-{s.name}.jpg"
            for when in ("before", "after")
            for s in setups
        }
        if not all(p.exists() for p in pictures.values()):
            skipped["no frames"] += 1
            continue

        ref = a.refs[n % len(a.refs)] if a.variant else None
        try:
            before, after = (
                look(
                    [
                        frame(picture(pictures[w, s.name], ref, s.name, stats), s)
                        for s in setups
                    ]
                )
                for w in ("before", "after")
            )
        except NoSheet:
            skipped["no sheet"] += 1
            continue
        new = relabel(
            ep,
            before,
            after,
            body_height(ep.block.kind, kinds),
            f"{a.batch}-{ep.batch_id}",
        )
        if new is None:
            skipped["picked brick not seen"] += 1
            continue
        truth = picked_truth(ep)
        if truth is not None:
            for i, b in enumerate((ep.block, new.block)):
                errors[ep.block.kind][i].append(
                    math.dist((b.x, b.y), (truth["x"], truth["y"]))
                )
        same[0] += new.outcome == ep.outcome
        same[1] += 1
        copy = a.out / "raw" / ep.source / ep.time[:10] / ep.id
        shutil.copytree(folder, copy, dirs_exist_ok=True)
        (copy / "episode.json").write_text(log.to_line(new))
        manifest = copy / "manifest.json"
        if manifest.exists():
            m = json.loads(manifest.read_text())
            manifest.write_text(json.dumps({**m, "batch_id": new.batch_id}))

    print(
        f"{same[1]} relabelled into {a.out}, {dict(skipped) or 'none'} skipped; {same[0]} kept their outcome"
    )
    for kind, (sim, seen) in sorted(errors.items()):
        print(
            f"{kind}: picked brick from the truth, median {median(sim):.2f} mm as the sim saw it,"
            f" {median(seen):.2f} mm as look saw it, over {len(seen)} attempts"
        )


if __name__ == "__main__":
    main()
