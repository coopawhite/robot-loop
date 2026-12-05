"""Probe pick alignment on held-out layouts and stage a half-strength v8 for simulation."""

import argparse
import json
import math
import random
from pathlib import Path

import torch

from robot_loop.adapters import local, net_policy
from robot_loop.adapters.isaac.fast import camera
from robot_loop.domain.model import Block
from robot_loop.domain.stack import ORDER


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage", action="store_true")
    args = parser.parse_args()
    policies = {
        f"v{i}": local.load_policy(f"policies/v{i}.json") for i in (0, 4, 8, 10)
    }
    half = local.load_policy("policies/v8.json")
    with torch.no_grad():
        half.net.pick[-1].weight.mul_(0.5)
        half.net.pick[-1].bias.mul_(0.5)
    policies["half-pick-v8"] = half
    if args.stage:
        folder = Path("sim/issue157")
        folder.mkdir(exist_ok=True)
        net_policy.save(half.net, folder / "half.pt")
        meta = json.loads(Path("policies/v8.json").read_text())
        meta.update(version=-157, network="half.pt")
        (folder / "half.json").write_text(json.dumps(meta))
    targets = json.loads(Path("calibration/robot.json").read_text())["targets"]
    for regime in ("look", "servo"):
        bias, sigma = camera(regime)
        counts = dict.fromkeys(policies, 0)
        for seed in range(157000, 157256):
            layout = random.Random(seed)
            noise = random.Random(seed + 10000)
            bx, by = bias(noise)
            kind = layout.choice(ORDER)
            target = layout.choice(targets)
            x = target["x"] + layout.uniform(-10, 10)
            y = target["y"] + layout.uniform(-10, 10)
            angle = layout.uniform(-90, 90)
            block = Block(
                "",
                kind,
                x + bx + noise.gauss(0, sigma),
                y + by + noise.gauss(0, sigma),
                angle,
                0,
            )
            for name, policy in policies.items():
                correction = policy.correction(block)
                residual = math.hypot(
                    block.x + correction.dx - x, block.y + correction.dy - y
                )
                counts[name] += residual <= 5
        print(regime, counts)


if __name__ == "__main__":
    main()
