"""Compare one no-motion re-observation against the v0 stack loop in the fake world."""

import json
import math
import random
from collections import Counter
from dataclasses import replace

from robot_loop.adapters import block_file, local
from robot_loop.adapters.fake.world import World
from robot_loop.adapters.robot import calibration
from robot_loop.application.stack_run import run_cycles
from robot_loop.domain import stack

N = 100


def reobserve_empty(observe):
    """Give one empty observation one fresh read before passing it to the planner.

    >>> reobserve_empty(iter(([1],)).__next__)
    [1]
    >>> reobserve_empty(iter(([], [1])).__next__)
    [1]
    >>> reobserve_empty(iter(([], [])).__next__)
    []
    """
    return observe() or observe()


class SimulatedBody:
    def __init__(self, world, fault, retry):
        self.world = world
        self.fault = fault
        self.look = self.observe
        if retry:
            self.look = lambda: reobserve_empty(self.observe)
        self.reads = 0
        self.moves = 0

    def observe(self):
        self.reads += 1
        if self.fault == "persistent" or (
            self.fault == "transient" and self.reads == 1
        ):
            return []
        return self.world.seen()

    def move(self, *move):
        self.moves += 1
        x, y, height, cup, _angle = move
        self.world.arrived(x, y, height, cup)
        return "arrived"

    def state(self):
        return {"holding": self.world.held is not None}

    def snapshot(self):
        return ""

    def images(self):
        return {}

    def camera_setups(self):
        return ()


def cycle(seed, fault, retry, tower, policy):
    rng = random.Random(seed)
    world = World([], rng=random.Random(seed))
    world.scatter(tower.free, rng)
    if fault == "failed_steps":
        world.bias = (20.0, 0.0)
    if fault == "mismatch":
        world.blocks[0] = replace(world.blocks[0], x=tower.spot.x, y=tower.spot.y)
    body = SimulatedBody(world, fault, retry)
    pauses = []

    def reset(reason):
        pauses.append(reason)
        return False

    episodes = run_cycles(
        body, policy, tower, 1, "fake", lambda _: None, rng, reset, say=lambda _: None
    )
    if fault in {"persistent", "mismatch"}:
        assert len(pauses) == 1 and body.moves == 0
    return pauses, any(
        ep.task == "stack" and ep.level == len(tower.order) - 1 and ep.reward
        for ep in episodes
    )


def rate(count, n):
    p = count / n
    z = 1.959963984540054
    denominator = 1 + z**2 / n
    centre = (p + z**2 / (2 * n)) / denominator
    radius = z * math.sqrt(p * (1 - p) / n + z**2 / (4 * n**2)) / denominator
    return {
        "count": count,
        "n": n,
        "wilson_95_pct": [
            round(100 * v, 1) for v in (centre - radius, centre + radius)
        ],
    }


def main():
    cal = calibration.load("calibration/fake.json")
    tower = stack.Tower(
        stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park
    )
    policy = local.load_policy("policies/v0.json")
    for fault in ("none", "transient", "persistent", "mismatch", "failed_steps"):
        for retry in (False, True):
            pauses = Counter()
            stacks = 0
            for seed in range(N):
                reasons, built = cycle(seed, fault, retry, tower, policy)
                pauses.update(reasons)
                stacks += built
            print(
                json.dumps(
                    {
                        "fault": fault,
                        "retry": retry,
                        "resets": rate(pauses.total(), N),
                        "pause_reasons": {
                            reason: rate(count, N) for reason, count in pauses.items()
                        },
                        "towers_built": rate(stacks, N),
                    }
                )
            )


if __name__ == "__main__":
    main()
