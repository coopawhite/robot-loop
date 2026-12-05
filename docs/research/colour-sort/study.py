"""Run the paired colour sorting experiment on the local fake plate."""

import argparse
import gzip
import json
import math
import random
import xml.etree.ElementTree as ET
from collections import Counter
from dataclasses import asdict
from pathlib import Path

from robot_loop.adapters.fake.world import World
from robot_loop.application.attempt import attempt
from robot_loop.domain.learn import train
from robot_loop.domain.log import to_line
from robot_loop.domain.model import Target
from robot_loop.domain.policy import Policy, from_json, to_json
from robot_loop.domain.sorting import ZONES, sort_targets, sort_verdict
from robot_loop.domain.triage import wilson


class LocalPlate:
    def __init__(self, world):
        self.world = world

    def look(self):
        return self.world.seen()

    def move(self, x, y, height, cup, angle):
        self.world.arrived(x, y, height, cup)
        return "arrived"

    def state(self):
        return {"holding": self.world.held is not None}

    def snapshot(self):
        return ""


def cycle(policy, seed, bias, phase):
    layout = random.Random(seed)
    world = World([], bias=bias, noise_mm=2, rng=random.Random(seed + 10000))
    spots = tuple(
        Target(x + layout.uniform(-15, 15), y + layout.uniform(-15, 15))
        for x in (-325, -65)
        for y in (190, 325)
    )
    world.scatter(spots, layout)
    body = LocalPlate(world)
    scatter = [asdict(b) for b in world.blocks]
    initial = body.look()
    episodes = []
    for block, target in sort_targets(initial):
        truth = None
        if phase == "train":
            truth = asdict(
                min(
                    (b for b in world.blocks if b.kind == block.kind),
                    key=lambda b: math.hypot(b.x - block.x, b.y - block.y),
                )
            )
        episodes.append(
            attempt(
                body,
                policy,
                block,
                target,
                "fake",
                task="sort",
                others=tuple(b for b in initial if b != block),
                truth=truth,
                batch_id=f"{phase}-{seed}-v{policy.version}",
            )
        )
    seen = body.look()
    camera = sort_verdict(seen, world.kinds)
    physical = (
        sort_verdict(world.blocks, world.kinds) if world.held is None else "still_held"
    )
    return episodes, {
        "seed": seed,
        "scatter": scatter,
        "seen": [asdict(b) for b in seen],
        "final": [asdict(b) for b in world.blocks],
        "grips": [any(m["state"]["holding"] for m in ep.moves) for ep in episodes],
        "camera": camera,
        "world": physical,
        "complete": camera == physical == "sorted",
        "steps": [ep.outcome for ep in episodes],
    }


def main(out):
    cell = (
        Path(__file__).resolve().parents[3]
        / "vendor/lr_mate_starter/cell_model/urdf/lrmate200ic5l_cell.urdf"
    )
    model = ET.parse(cell)
    origin = model.find("./joint[@name='cell_floor-plate']/origin")
    box = model.find("./link[@name='plate']/collision/geometry/box")
    cx, cy, _ = [1000 * float(v) for v in origin.attrib["xyz"].split()]
    width, depth, _ = [1000 * float(v) for v in box.attrib["size"].split()]
    for zone in ZONES.values():
        if (
            2 * abs(zone.x - cx) + zone.width > width
            or 2 * abs(zone.y - cy) + zone.depth > depth
        ):
            raise ValueError("sorting zone extends beyond the FANUC plate")
    out.mkdir(parents=True, exist_ok=True)
    baseline = Policy(version=0)
    bias = (8, 6)
    training = [
        ep for seed in range(40) for ep in cycle(baseline, seed, bias, "train")[0]
    ]
    saved = to_json(train(training, baseline, sources=("fake",)))
    (out / "policy.json").write_text(saved)
    learned = from_json(saved)
    summary = {"training_steps": dict(Counter(ep.outcome for ep in training))}
    with (
        gzip.open(out / "episodes.jsonl.gz", "wt") as log,
        (out / "cycles.jsonl").open("w") as rows,
    ):
        for ep in training:
            print(to_line(ep), file=log)
        for condition, offset in (("bias", bias), ("control", (0, 0))):
            paired = []
            for policy in (baseline, learned):
                cases = []
                for seed in range(1000, 1120):
                    episodes, row = cycle(policy, seed, offset, condition)
                    for ep in episodes:
                        print(to_line(ep), file=log)
                    print(
                        json.dumps(
                            dict(condition=condition, policy=policy.version, **row)
                        ),
                        file=rows,
                    )
                    cases.append(row)
                hits = [r["complete"] for r in cases]
                paired.append(hits)
                summary[f"{condition}_v{policy.version}"] = {
                    "complete": sum(hits),
                    "cycles": len(hits),
                    "ci95": wilson(sum(hits), len(hits)),
                    "steps": dict(Counter(s for r in cases for s in r["steps"])),
                    "missed_grips": sum(not grip for r in cases for grip in r["grips"]),
                    "world": dict(Counter(r["world"] for r in cases)),
                    "camera": dict(Counter(r["camera"] for r in cases)),
                }
            pairs = list(zip(*paired, strict=True))
            summary[condition + "_pairs"] = {
                "wins": pairs.count((False, True)),
                "losses": pairs.count((True, False)),
            }
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    main(parser.parse_args().output)
