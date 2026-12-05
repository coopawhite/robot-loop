"""Run matched full-tower attempts in the repository's local MuJoCo cell."""

import copy
import json
import random
import sys
from pathlib import Path

import torch

from robot_loop import adapters
from robot_loop.adapters import block_file, net_policy
from robot_loop.adapters.isaac.fast import measured_bias
from robot_loop.adapters.robot import calibration
from robot_loop.application.stack_run import stack_run
from robot_loop.domain import stack
from robot_loop.domain.policy import Policy

adapters.__path__.append(str(Path(sys.argv[1]) / "robot_loop/adapters"))
from robot_loop.adapters.mujoco.body import MuJoCoBody


class Body(MuJoCoBody):
    def camera_setups(self):
        return {}


def main():
    cal = calibration.load("calibration/robot.json")
    tower = stack.Tower(
        stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park
    )
    proposal = json.loads(
        Path("docs/research/llm-weight-edits/api_proposal.json").read_text()
    )
    api = net_policy.load("policies/v8.json")
    with torch.no_grad():
        for tensor in (api.net.pick[-1].weight, api.net.pick[-1].bias):
            tensor[:2].mul_(proposal["answer"]["scale"])
    policies = {
        "v0": Policy(version=0),
        "v8": net_policy.load("policies/v8.json"),
        "api": api,
        "ppo": net_policy.load(Path(sys.argv[2]) / "gradient.json"),
    }
    start = 20000
    if "--ablation" in sys.argv:
        start = 21000
        policies.pop("v8")
        for scale in (0.0, 0.5):
            candidate = copy.deepcopy(api)
            with torch.no_grad():
                candidate.net.place[-1].weight.mul_(scale)
                candidate.net.place[-1].bias.mul_(scale)
            policies[f"place_{scale}"] = candidate
    if "--joint" in sys.argv:
        start = 23000 if "--servo" in sys.argv else 22000
        policies.pop("v8")
        candidate = copy.deepcopy(api)
        with torch.no_grad():
            for head in (candidate.net.pick, candidate.net.place):
                head[-1].weight.mul_(0.1)
                head[-1].bias.mul_(0.1)
        policies["joint_0.1"] = candidate
    for seed in range(start, start + int(sys.argv[3])):
        for name, policy in policies.items():
            body = Body(speed=5)
            rng = random.Random(seed)
            body.scatter(tower.free, rng)
            body.camera_error = (rng.gauss(0, 1.3), rng.gauss(0, 1.3))
            if "--servo" in sys.argv:
                body.camera_error = measured_bias(rng)
            steps, placed, why = stack_run(
                body,
                policy,
                tower,
                "stack",
                (),
                "mujoco",
                lambda _: None,
                rng,
                say=lambda _: None,
            )
            print(
                json.dumps(
                    {
                        "seed": seed,
                        "policy": name,
                        "placed": len(placed),
                        "why": why,
                        "steps": [(ep.level, ep.outcome) for ep in steps],
                    }
                ),
                flush=True,
            )


if __name__ == "__main__":
    main()
