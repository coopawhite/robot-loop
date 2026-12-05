"""Stack and unstack runs: one attempt per block until the tower stands or is taken down, and cycles of both."""

import random
import uuid
from collections.abc import Callable
from dataclasses import replace

from robot_loop.application.attempt import CameraLost, attempt, grip_press_of, planned
from robot_loop.domain import stack
from robot_loop.domain.bundle import Telemetry, with_images
from robot_loop.domain.model import Episode
from robot_loop.domain.policy import Policy
from robot_loop.ports import Body

RELOOKS = 2  # extra looks before a stack step is planned from the remembered cell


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
    unjudged: bool = False,
) -> tuple[list[Episode], tuple[str, ...], str]:
    """Runs one stack or unstack run from `placed`: its steps, the tower's kinds after it, and why it stopped early or ''.

    A stack step the looks can't plan comes from the remembered cell: the tower in `placed` and the loose blocks last seen.
    With `unjudged`, a step whose after-look loses the cameras isn't published, and the next look counts it as placed
    when the tower shows it.

    `check(step, correction, moves)` answers why the planned step must not move, or ''; `label(ep)` gives the episode
    as published; `cancelled()` raises to end the run before a step; `truth()` gives the true scene recorded with each step."""
    stack_id, steps, failures, cell, pending = uuid.uuid4().hex, [], 0, (), ""
    while not stack.done(task, placed, tower.order):
        cancelled()
        step, note = None, ""
        for _ in range(1 + RELOOKS if task == "stack" else 1):
            seen = body.look()
            cell = stack.remember(cell, seen, tower.spot)
            if pending and stack.tower_stands(seen, stack.after(task, placed, pending), tower.spot, tower.kinds):
                placed, failures = stack.after(task, placed, pending), 0
                say(f"  the unjudged {pending} stands on the tower")
            pending = ""
            if stack.done(task, placed, tower.order):
                return steps, placed, ""
            if task == "stack":
                step = stack.next_step(seen, placed, tower.order, tower.spot, tower.kinds)
            else:
                step = stack.next_unstack(seen, placed, tower.spot, tower.free)
            if step is not None:
                break
        if step is None and task == "stack":
            over = stack.above_tower(seen, placed, tower.spot, tower.kinds)
            if over:
                return steps, placed, f"the cameras see {over} on the stack spot, above the tower the run built"
            step = stack.remembered_step(cell, placed, tower.order, tower.spot, tower.kinds)
            note = "planned from the remembered cell: the looks didn't show the tower and the next block as placed"
        if step is None:
            return steps, placed, "the tower or the next block isn't where the step needs it"
        if note:
            say(f"  {note}")
        height = stack.body_height(step.block.kind, tower.kinds)
        others = tuple(b for b in (*seen, *cell) if b != step.block)
        stop = check(step, *planned(policy, step.block, step.target, explore_mm, rng, height, step.level, others, task, tower.park, grip_press_of(body)))
        if stop:
            return steps, placed, stop
        try:
            ep = label(replace(attempt(
                body, policy, step.block, step.target, source, explore_mm, rng, truth=truth(), batch_id=batch_id,
                height=height, others=others, level=step.level, task=task, stack_id=stack_id, park=tower.park,
            ), note=note))
        except CameraLost as e:
            if not (unjudged and e.moved):
                raise
            cell, pending, failures = stack.forget(cell, step.block), step.block.kind, failures + 1
            say(f"  {task} level {step.level} {step.block.kind}: unjudged, {e}")
            if failures >= max_failures:
                return steps, placed, f"{failures} steps in a row failed"
            continue
        cell = stack.forget(cell, step.block)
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
    unjudged: bool = False,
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
                check=check, label=label, cancelled=cancelled, truth=truth, unjudged=unjudged,
            )
            episodes += steps
            if why:
                if not reset(why):
                    return episodes
                break
    return episodes
