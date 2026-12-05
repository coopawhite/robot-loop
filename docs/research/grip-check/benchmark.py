"""Measure complete pick-step timing against the loopback fake controller."""

import argparse
import json
import random
from pathlib import Path

from robot_loop.adapters.fake.body import FakeBody
from robot_loop.adapters.fake.world import World, random_block
from robot_loop.domain.model import Target
from robot_loop.domain.policy import from_json
from sim.grip_check import measure, summarise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--seed", type=int, default=29155)
    parser.add_argument("--seeds", type=int, default=12)
    args = parser.parse_args()
    policy = from_json(Path("policies/v0.json").read_text())
    rows = []
    for seed in range(args.seed, args.seed + args.seeds):
        arms = [(fault, mode) for fault in ("clean", "seal", "lift") for mode in ("off", "signal", "vision")]
        random.Random(seed).shuffle(arms)
        for fault, mode in arms:
            rng = random.Random(seed)
            world = World([], bias=(0, 0), rng=rng)
            world.blocks.append(random_block(rng, world.kinds))
            body = FakeBody(world, f"127.0.0.1:{args.port}")
            target = Target(-200, 590)
            rows.append(measure(body, body.look()[0], target, policy, fault, mode, seed, "fake"))
    print(json.dumps({"trials": rows, "summary": summarise(rows)}, indent=2))


if __name__ == "__main__":
    main()
