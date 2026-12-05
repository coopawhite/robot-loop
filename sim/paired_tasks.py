"""Compare task controllers using matched cases and independently judged outcomes."""

import argparse
import json
from dataclasses import asdict, dataclass
from typing import Literal

from sim.fault_study import wilson


@dataclass(frozen=True)
class TaskResult:
    initial_case: dict
    intervention: dict | None
    feedback: tuple[str, ...]
    failure_labels: tuple[str, ...]
    task_passed: bool
    final_state: list[dict]
    controller: str
    trace: tuple[dict, ...]


def compare(pairs):
    """Score paired controllers on cases where both encountered the same intervention."""
    for reference, candidate in pairs:
        if (
            reference.initial_case != candidate.initial_case
            or reference.intervention != candidate.intervention
        ):
            raise ValueError(
                "controllers did not receive the same case and intervention"
            )
    exposed = [(a, b) for a, b in pairs if a.intervention is not None]
    return {
        "matched_interventions": wilson(len(exposed), len(pairs)),
        "reference_completion": wilson(
            sum(a.task_passed for a, _ in exposed), len(exposed)
        ),
        "candidate_completion": wilson(
            sum(b.task_passed for _, b in exposed), len(exposed)
        ),
        "candidate_only_completed": wilson(
            sum(b.task_passed and not a.task_passed for a, b in exposed), len(exposed)
        ),
        "reference_only_completed": wilson(
            sum(a.task_passed and not b.task_passed for a, b in exposed), len(exposed)
        ),
        "candidate_detection": wilson(
            sum(bool(b.failure_labels) for _, b in exposed), len(exposed)
        ),
        "candidate_recovery": wilson(
            sum(bool(b.failure_labels) and b.task_passed for _, b in exposed),
            len(exposed),
        ),
    }


def fake_timeout_cases(samples: int, seed: int, port: int):
    """Adapt placement and stacking to the same pre-dispatch timeout experiment."""
    import math
    import random

    from robot_loop.adapters import block_file
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World
    from robot_loop.adapters.faults import Fault
    from robot_loop.adapters.local import load_policy
    from robot_loop.adapters.robot import calibration
    from robot_loop.application.attempt import attempt
    from robot_loop.application.stack_run import stack_run
    from robot_loop.domain import stack
    from robot_loop.domain.judge import judge
    from robot_loop.domain.model import Target

    cal = calibration.load("calibration/fake.json")
    tower = stack.Tower(stack.ORDER, cal.stack, cal.targets, block_file.load())
    policy = load_policy("policies/v0.json")
    world = World([], bias=(0, 0), noise_mm=0)
    body = FakeBody(world, address=f"127.0.0.1:{int(port)}")
    destination = Target(-165, 480)

    def run(task: Literal["stack", "place"], case_seed: int, retry: bool, inject: bool):
        rng = random.Random(case_seed)
        body.fault = Fault("move_timeout", float(inject), random.Random(case_seed))
        if task == "stack":
            body.scatter(tower.free, rng)
        else:
            body.randomise(rng)
        start = list(world.blocks)
        target = tower.spot if task == "stack" else destination
        if task == "stack":
            episodes, _, _ = stack_run(
                body,
                policy,
                tower,
                "stack",
                (),
                "fake",
                lambda _telemetry: None,
                rng,
                say=lambda _line: None,
                max_failures=2 if retry else 1,
            )
            final = sorted(world.blocks, key=lambda block: block.top)
            heights = [
                stack.surface(tower.order[:i], tower.kinds)
                for i in range(1, len(tower.order) + 1)
            ]
            passed = tuple(block.kind for block in final) == tower.order and all(
                math.dist((block.x, block.y), (target.x, target.y)) <= 10
                and abs(block.top - height) <= 5
                for block, height in zip(final, heights, strict=True)
            )
        else:
            episodes = [attempt(body, policy, body.look()[0], target, "fake")]
            if retry and episodes[0].outcome == "move_failed":
                episodes.append(attempt(body, policy, body.look()[0], target, "fake"))
            passed = judge(start[0], target, world.blocks, start[0].top) == "placed"
        first = episodes[0].moves[0]
        event = (
            {
                "event": "move_timeout",
                "action_index": 0,
                "command": first["to"],
                "answer": first["answer"],
            }
            if body.fault.fired and first["answer"] == "timeout"
            else None
        )
        return TaskResult(
            initial_case={
                "task": task,
                "seed": case_seed,
                "start": [asdict(block) for block in start],
                "target": asdict(target),
            },
            intervention=event,
            feedback=tuple(ep.outcome for ep in episodes),
            failure_labels=tuple(ep.outcome for ep in episodes if not ep.reward),
            task_passed=passed,
            final_state=[asdict(block) for block in world.blocks],
            controller="v0-bounded-retry" if retry else "v0-stop",
            trace=tuple(asdict(ep) for ep in episodes),
        )

    report = {}
    for task in ("stack", "place"):
        clean = [
            run(task, case_seed, False, False)
            for case_seed in range(seed, seed + samples)
        ]
        pairs = [
            (run(task, case_seed, False, True), run(task, case_seed, True, True))
            for case_seed in range(seed, seed + samples)
        ]
        if any(
            control.initial_case != reference.initial_case or control.intervention
            for control, (reference, _) in zip(clean, pairs, strict=True)
        ):
            raise ValueError("unfaulted controls differ from the faulted initial case")
        report[task] = {
            "clean_completion": wilson(
                sum(row.task_passed for row in clean), len(clean)
            ),
            "paired_scores": compare(pairs),
            "clean": [asdict(row) for row in clean],
            "pairs": [[asdict(a), asdict(b)] for a, b in pairs],
        }
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Compare pre-dispatch timeout handling on the loopback fake controller."
    )
    parser.add_argument("--samples", type=int, default=8)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    print(json.dumps(fake_timeout_cases(args.samples, args.seed, args.port), indent=2))
