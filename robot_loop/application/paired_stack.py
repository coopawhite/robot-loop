"""Run paired stack trials using preassigned reset seeds and brick layouts."""

import random
from dataclasses import dataclass, replace
from itertools import permutations

from robot_loop.application.attempt import CameraLost
from robot_loop.application.stack_run import stack_run
from robot_loop.domain import stack
from robot_loop.domain.learn import fit
from robot_loop.domain.model import Correction, Episode
from robot_loop.domain.policy import SHARED, Policy
from robot_loop.ports import NoSheet


@dataclass(frozen=True)
class Layout:
    id: str
    spots: tuple[int, ...]
    offsets: tuple[tuple[float, float, float], ...]
    seed: int
    candidate_first: bool


def split_layouts(
    spots: int, brick_kinds: tuple[str, ...], development: int, holdout: int, seed: int
):
    configurations = {
        tuple(sorted(zip(layout, brick_kinds))): layout
        for layout in permutations(range(spots), len(brick_kinds))
    }
    if len(configurations) < 2 or min(development, holdout) < 1:
        raise ValueError("the split needs development and held-out configurations")
    rng = random.Random(seed)
    layouts = sorted(configurations.values())
    rng.shuffle(layouts)
    boundary = max(1, len(layouts) // 3)

    def make(split, options, order):
        plan = []
        for index, first in enumerate(order):
            layout = options[index % len(options)]
            offsets = tuple(
                tuple(round(rng.uniform(-2, 2), 3) for _ in range(3)) for _ in layout
            )
            plan.append(
                Layout(
                    f"{split}-{index + 1}", layout, offsets, rng.getrandbits(63), first
                )
            )
        return plan

    order = [bool(rng.getrandbits(1)) for _ in range(holdout)]
    return make("development", layouts[:boundary], [False] * development), make(
        "holdout", layouts[boundary:], order
    )


def layout_targets(spots, layout: Layout):
    return tuple(
        replace(
            spots[i], x=spots[i].x + dx, y=spots[i].y + dy, angle=spots[i].angle + da
        )
        for i, (dx, dy, da) in zip(layout.spots, layout.offsets, strict=True)
    )


def camera_policy(samples) -> Policy:
    dx, dy, slope = fit(samples)
    return Policy(
        1, {SHARED: Correction(dx, dy)}, slopes={SHARED: slope} if slope else {}
    )


@dataclass(frozen=True)
class Trial:
    completed: bool | None
    reason: str
    episodes: list[Episode]


def paired_trials(
    body, tower, plan, baseline, candidate, reset, source, cancelled=lambda: None
):
    """Yield each layout with a result per arm, even when there were no moves."""
    for layout in plan:
        arms = (("baseline", baseline), ("candidate", candidate))
        results = {}
        for name, policy in reversed(arms) if layout.candidate_first else arms:
            cancelled()
            recorded = []
            try:
                reset(layout)
                _, placed, reason = stack_run(
                    body,
                    policy,
                    tower,
                    "stack",
                    (),
                    source,
                    lambda t, recorded=recorded: recorded.append(t.episode),
                    random.Random(layout.seed),
                    say=lambda _: None,
                    cancelled=cancelled,
                )
            except (NoSheet, CameraLost) as error:
                results[name] = Trial(None, str(error), recorded)
            else:
                results[name] = Trial(
                    stack.done("stack", placed, tower.order), reason, recorded
                )
        yield layout, results
