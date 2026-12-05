"""Evaluate fixed held-out stacks against the loopback fake controller, or report saved paired evidence.
uv run python -m robot_loop.cmd.paired_eval [--read FILE]
"""

import argparse
import random
from dataclasses import asdict
from pathlib import Path

from robot_loop.adapters import block_file, paired_report, stack_report
from robot_loop.adapters.fake.body import FakeBody
from robot_loop.adapters.fake.world import MEASURED_SLOPE, World
from robot_loop.adapters.robot import calibration
from robot_loop.application.paired_stack import (
    camera_policy,
    layout_targets,
    split_layouts,
    stack_trials,
)
from robot_loop.domain import stack
from robot_loop.domain.model import Block
from robot_loop.domain.moves import CUP_OFF
from robot_loop.domain.policy import Policy


def local_evaluation(args, port):
    cal = calibration.load("calibration/fake.json")
    kinds = block_file.load()
    names = sorted(kinds)
    tower = stack.Tower(stack.ORDER, cal.stack, cal.targets, kinds, cal.park)
    brick_kinds = tuple(stack.kind_of(name) for name in names)
    dev, holdout = split_layouts(len(cal.targets), brick_kinds, 8, 16, args.seed)
    world = World([], bias=(8.0, -5.0), slope=MEASURED_SLOPE)
    body = FakeBody(world, f"127.0.0.1:{port}")

    def reset(layout):
        world.blocks = [
            Block(
                kinds[name].colour,
                stack.kind_of(name),
                spot.x,
                spot.y,
                spot.angle,
                kinds[name].height,
            )
            for name, spot in zip(
                names, layout_targets(tower.free, layout), strict=True
            )
        ]
        world.held, world.grab = None, (0.0, 0.0)
        world.rng = random.Random(layout.seed)

    def reset_trial(layout):
        if body.move(*tower.park, CUP_OFF, 0.0) != "arrived":
            raise RuntimeError("fake controller could not reach the trial start pose")
        reset(layout)

    samples = []
    for layout in dev:
        reset(layout)
        for actual, observed in zip(world.blocks, world.seen(), strict=True):
            samples.append(
                (
                    observed.x,
                    observed.y,
                    actual.x - observed.x,
                    actual.y - observed.y,
                    1.0,
                )
            )
    v0 = Policy(version=0)
    calibrated = camera_policy(samples)
    baseline, candidate = {
        "calibrated": (v0, calibrated),
        "identical": (v0, v0),
        "reversed": (calibrated, v0),
    }[args.control]
    trials = stack_trials(
        body, tower, holdout, baseline, candidate, reset_trial, "fake"
    )
    paired_report.evaluate(
        args.out,
        holdout,
        (8, 16),
        trials,
        task="stack",
        signal="complete-tower/v1",
        source="loopback fake",
        seed=args.seed,
        control=args.control,
        development=[asdict(layout) for layout in dev],
        calibration_samples=samples,
        baseline=asdict(baseline),
        candidate=asdict(candidate),
    )


def show(path, expected_digest=None):
    trials, manifest = paired_report.show(path, expected_digest)
    if trials and manifest.get("task", "stack") == "stack":
        stack_report.show(trials)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=152)
    parser.add_argument(
        "--control",
        choices=("calibrated", "identical", "reversed"),
        default="calibrated",
    )
    parser.add_argument(
        "--out", type=Path, default=Path("outputs/honest-nines/local.json")
    )
    parser.add_argument(
        "--read", type=Path, help="report saved paired evidence without running a body"
    )
    parser.add_argument(
        "--expect-manifest", help="require this independently recorded manifest SHA-256"
    )
    args = parser.parse_args()
    if args.read:
        show(args.read, args.expect_manifest)
    else:
        from fake_robot import serve

        with serve(port=0, speed=5000) as server:
            try:
                local_evaluation(args, server.server_port)
            finally:
                server.shutdown()
        show(args.out)


if __name__ == "__main__":
    main()
