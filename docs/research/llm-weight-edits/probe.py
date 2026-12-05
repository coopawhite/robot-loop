"""One predeclared output-layer edit versus one PPO update on a local grip proxy."""

import argparse
import hashlib
import json
import random
from collections import Counter
from pathlib import Path

import torch

from robot_loop.adapters import block_file, net_policy
from robot_loop.adapters.isaac.touch import in_cup_room
from robot_loop.domain import bandit, stack
from robot_loop.domain.model import Block

checkpoint = Path("policies/v8.pt")
kinds = block_file.load()


def case(seed):
    rng = random.Random(seed)
    level = rng.randrange(len(stack.ORDER))
    kind = kinds[stack.ORDER[level] + "_1"]
    angle = rng.uniform(-30, 30) + rng.choice([0, 90])
    ex, ey = rng.gauss(0, 1.3), rng.gauss(0, 1.3)
    seen = Block(
        kind.colour,
        stack.ORDER[level],
        -190 + rng.uniform(-150, 150) + ex,
        440 + rng.uniform(-100, 100) + ey,
        angle,
        kind.height,
    )
    return bandit.observe(seen, level), kind, angle, ex, ey


def grip(scene, action):
    _, kind, angle, ex, ey = scene
    pick, _ = bandit.corrections(action, angle, 0)
    return int(in_cup_room((ex + pick.dx, ey + pick.dy), angle, kind))


def main():
    torch.set_num_threads(1)
    base, edited, control = (net_policy.load_net(checkpoint) for _ in range(3))
    learner = net_policy.Learner(net=control, seed=159)
    rows, clusters = [], Counter()
    for seed in range(64):
        scene = case(seed)
        action = learner.act(scene[0])
        reward = grip(scene, action)
        rows.append({"obs": scene[0], "action": action, "reward": reward})
        clusters[f"{scene[1].name} grip={reward}"] += 1
    learner.learn(rows)
    # The look-camera proxy has zero mean bias in both position coordinates.
    with torch.no_grad():
        edited.pick[-1].weight[:2].zero_()
        edited.pick[-1].bias[:2].zero_()
    parser = argparse.ArgumentParser()
    parser.add_argument("--export-dir", type=Path)
    export = parser.parse_args().export_dir
    if export:
        export.mkdir(parents=True, exist_ok=False)
        for name, net, version in [
            ("edit", edited, -1591),
            ("gradient", control, -1592),
        ]:
            net_policy.save(net, export / f"{name}.pt")
            (export / f"{name}.json").write_text(
                json.dumps(
                    {
                        "network": f"{name}.pt",
                        "version": version,
                        "hover_mm": 50,
                        "trained_on": ["local:159"],
                    }
                )
            )
    scores = {}
    for seed in range(10000, 10256):
        scene = case(seed)
        actions = [[0] * 6] + [net.mean(scene[0]) for net in (base, control, edited)]
        scores[seed] = [grip(scene, action) for action in actions]
    print(
        json.dumps(
            {
                "checkpoint_sha256": hashlib.sha256(
                    checkpoint.read_bytes()
                ).hexdigest(),
                "proposal": "pick.4.weight[:2] and pick.4.bias[:2]: delta = -original",
                "clusters": clusters,
                "torch": torch.__version__,
                "train_seeds": [0, 63],
                "columns": ["v0", "v8", "PPO", "edit"],
                "scores": scores,
            }
        )
    )


if __name__ == "__main__":
    main()
