"""Stack and unstack runs: one attempt per block until the tower stands or is taken down, and cycles of both."""

import random
import uuid
from collections.abc import Callable

from robot_loop.application.attempt import (
    attempt,
    grip_press_of,
    planned,
    reseat_moves,
    reseated,
)
from robot_loop.domain import stack
from robot_loop.domain.bundle import Telemetry, with_images
from robot_loop.domain.model import Block, Correction, Episode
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
    reseats: int = 0,
    seen: list[Block] | None = None,
) -> tuple[list[Episode], tuple[str, ...], str]:
    """Runs one stack or unstack run from `placed`: its steps, the tower's kinds after it, and why it stopped early or ''.

    `check(step, correction, moves)` answers why the planned step must not move, or ''; `label(ep)` gives the episode
    as published; `cancelled()` raises to end the run before a step; `truth()` gives the true scene recorded with each step.
    With `reseats` above 0, a step onto a brick that the cup let go off its studs is not_seated, and a not_seated step
    is picked up and set down on the brick under it, as seen before the step, up to `reseats` more times.
    `seen` is what the cameras saw since the arm last moved; a step that moved looks again, and the next step plans from it."""
    stack_id, steps, failures = uuid.uuid4().hex, [], 0
    while not stack.done(task, placed, tower.order):
        cancelled()
        if seen is None:
            seen = body.look()
        if task == "stack":
            step = stack.next_step(seen, placed, tower.order, tower.spot, tower.kinds)
        else:
            step = stack.next_unstack(seen, placed, tower.spot, tower.free)
        if step is None:
            return steps, placed, "the tower or the next block isn't where the step needs it"
        height, others = stack.body_height(step.block.kind, tower.kinds), tuple(b for b in seen if b != step.block)
        park = tower.park if stack.done(task, stack.after(task, placed, step.block.kind), tower.order) else None
        stop = check(step, *planned(policy, step.block, step.target, explore_mm, rng, height, step.level, others, task, park, grip_press_of(body)))
        if stop:
            return steps, placed, stop
        under = stack.below(seen, step, task) if reseats else None
        ep = attempt(
            body, policy, step.block, step.target, source, explore_mm, rng, truth=truth(), batch_id=batch_id,
            height=height, others=others, level=step.level, task=task, stack_id=stack_id, park=park,
        )
        ep = label(stack.on_studs(ep, under) if under else ep)
        publish(with_images(ep, body.images(), body.camera_setups()))
        steps.append(ep)
        say(f"  {task} level {step.level} {step.block.kind}: {ep.outcome}")
        for n in range(reseats if under else 0):
            if ep.outcome != "not_seated" or stack.let_go(ep.moves) is None:
                break
            block, place = stack.reseat_step(ep, under, height)
            moves = reseat_moves(policy, block, step.target, place, height, list(others), park, grip_press_of(body))
            say(f"  reseat {n + 1} of {reseats}: the {block.kind} goes onto the brick under it at X {under.x:.1f} Y {under.y:.1f}")
            stop = check(stack.Step(block, step.target, step.level), Correction(), moves)
            if stop:
                return steps, placed, stop
            ep = label(stack.on_studs(reseated(body, ep, block, place, moves, height, truth()), under))
            publish(with_images(ep, body.images(), body.camera_setups()))
            steps.append(ep)
            say(f"  {task} level {step.level} {step.block.kind}, reseat {n + 1}: {ep.outcome}")
        seen = None if ep.outcome == "move_failed" else [Block(**b) for b in ep.seen]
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
    reseats: int = 0,
    seen: list[Block] | None = None,
) -> list[Episode]:
    """Builds and takes down the tower `cycles` times from scattered blocks; `reset(reason)` scatters them again, or answers False to stop.

    `seen` is what the cameras saw before the first step, when the arm hasn't moved since."""
    episodes = []
    for _ in range(cycles):
        if stopped():
            break
        placed = ()
        for task in ("stack", "unstack"):
            steps, placed, why = stack_run(
                body, policy, tower, task, placed, source, publish, rng, explore_mm, batch_id, say,
                check=check, label=label, cancelled=cancelled, truth=truth, reseats=reseats, seen=seen,
            )
            seen = None
            episodes += steps
            if why:
                if not reset(why):
                    return episodes
                break
    return episodes
