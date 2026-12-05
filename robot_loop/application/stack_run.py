"""Stack and unstack runs: one attempt per block until the tower stands or is taken down, and cycles of both."""

import random
import uuid
from collections.abc import Callable
from dataclasses import replace

from robot_loop.application.attempt import attempt, grip_press_of, planned
from robot_loop.domain import stack
from robot_loop.domain.bundle import Telemetry, with_images
from robot_loop.domain.model import Episode
from robot_loop.domain.policy import Policy
from robot_loop.ports import Body


def stack_run(
    body: Body,
    policy: Policy,
    tower: stack.Tower,
    task: str,
    placed: tuple[str, ...],
    source: str,
    publish: Callable[[Telemetry], None],
    rng: random.Random,
    explore_mm: float = 0.0,
    batch_id: str = "",
    say=print,
    max_failures: int = 3,
    check=lambda step, correction, moves: "",
    label=lambda ep: ep,
    cancelled=lambda: None,
    truth=lambda: None,
    choose=lambda task, seen, placed, step, images: (step, ""),
) -> tuple[list[Episode], tuple[str, ...], str]:
    """Runs one stack or unstack run from `placed`: its steps, the tower's kinds after it, and why it stopped early or ''.

    `check(step, correction, moves)` answers why the planned step must not move, or ''; `label(ep)` gives the episode
    as published; `cancelled()` raises to end the run before a step; `truth()` gives the true scene recorded with each step;
    `choose(task, seen, placed, step, images)` gives the step to take in place of the rule's step, and a note for the attempt."""
    stack_id, steps, failures = uuid.uuid4().hex, [], 0
    while not stack.done(task, placed, tower.order):
        cancelled()
        seen = body.look()
        if task == "stack":
            step = stack.next_step(seen, placed, tower.order, tower.spot, tower.kinds)
        else:
            step = stack.next_unstack(seen, placed, tower.spot, tower.free)
        step, note = choose(task, seen, placed, step, body.images)
        if step is None:
            return steps, placed, "the tower or the next block isn't where the step needs it"
        height, others = stack.body_height(step.block.kind, tower.kinds), tuple(b for b in seen if b != step.block)
        stop = check(step, *planned(policy, step.block, step.target, explore_mm, rng, height, step.level, others, task, tower.park, grip_press_of(body)))
        if stop:
            return steps, placed, stop
        ep = label(replace(attempt(
            body, policy, step.block, step.target, source, explore_mm, rng, truth=truth(), batch_id=batch_id,
            height=height, others=others, level=step.level, task=task, stack_id=stack_id, park=tower.park,
        ), note=note))
        publish(with_images(ep, body.images(), body.camera_setups()))
        steps.append(ep)
        say(f"  {task} level {step.level} {step.block.kind}: {ep.outcome}")
        if ep.reward:
            placed, failures = stack.after(task, placed, step.block.kind), 0
        else:
            failures += 1
            if failures >= max_failures:
                return steps, placed, f"{failures} steps in a row failed"
    return steps, placed, ""


def run_cycles(
    body: Body,
    policy: Policy,
    tower: stack.Tower,
    cycles: int,
    source: str,
    publish: Callable[[Telemetry], None],
    rng: random.Random,
    reset: Callable[[str], bool],
    explore_mm: float = 0.0,
    batch_id: str = "",
    say=print,
    check=lambda step, correction, moves: "",
    label=lambda ep: ep,
    stopped=lambda: False,
    cancelled=lambda: None,
    truth=lambda: None,
    choose=lambda task, seen, placed, step, images: (step, ""),
) -> list[Episode]:
    """Builds and takes down the tower `cycles` times from scattered blocks; `reset(reason)` scatters them again, or answers False to stop."""
    episodes = []
    for _ in range(cycles):
        if stopped():
            break
        placed = ()
        for task in ("stack", "unstack"):
            steps, placed, why = stack_run(
                body, policy, tower, task, placed, source, publish, rng, explore_mm, batch_id, say,
                check=check, label=label, cancelled=cancelled, truth=truth, choose=choose,
            )
            episodes += steps
            if why:
                if not reset(why):
                    return episodes
                break
    return episodes
