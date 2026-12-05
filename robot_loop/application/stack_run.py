"""Stack and unstack runs: one attempt per block until the tower stands or is taken down, and cycles of both."""

import random
import uuid
from collections.abc import Callable
from dataclasses import replace

from robot_loop.application.attempt import (
    attempt,
    grip_press_of,
    moves_for,
    place_for,
    planned,
)
from robot_loop.domain import recovery, stack
from robot_loop.domain.bundle import Telemetry, with_images
from robot_loop.domain.model import Correction, Episode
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
    *,
    benchmark_recovery: bool = False,
    reseat_supported: bool = False,
) -> tuple[list[Episode], tuple[str, ...], str]:
    """Runs one stack or unstack run from `placed`: its steps, the tower's kinds after it, and why it stopped early or ''.

    `check(step, correction, moves)` answers why the planned step must not move, or ''; `label(ep)` gives the episode
    as published; `cancelled()` raises to end the run before a step; `truth()` gives the true scene recorded with each step."""
    if benchmark_recovery and (source != "sim" or task != "stack"):
        raise ValueError("benchmark recovery requires a simulated stack")
    stack_id, steps, failures = uuid.uuid4().hex, [], 0
    pending: list[Episode] = []
    while not stack.done(task, placed, tower.order):
        cancelled()
        seen = body.look()
        step = None
        action, pick, replan = "", None, None
        if benchmark_recovery and pending:
            last = pending[-1]
            action = recovery.recovery_for(last.outcome, len(pending) - 1)
            if not action:
                return steps, placed, f"recovery stopped: {last.outcome}"
            if body.state().get("holding") is not False:
                return steps, placed, "recovery stopped: empty tool not confirmed"
            if action == "reseat":
                if not reseat_supported:
                    return steps, placed, "recovery stopped: reseat unavailable"
                reseat = recovery.reseat_plan(last, seen, tower)
                if reseat is None:
                    return steps, placed, "recovery stopped: reseat preconditions failed"
                step, replan = reseat
                pick = Correction()
        if step is None and task == "stack":
            if benchmark_recovery and not stack.tower_stands(seen, placed, tower.spot, tower.kinds):
                return steps, placed, "recovery stopped: tower mismatch"
            step = stack.next_step(seen, placed, tower.order, tower.spot, tower.kinds)
        elif step is None:
            step = stack.next_unstack(seen, placed, tower.spot, tower.free)
        if step is None:
            reason = "recovery stopped: no eligible block after re-observing" if action else (
                "the tower or the next block isn't where the step needs it"
            )
            return steps, placed, reason
        height = stack.body_height(step.block.kind, tower.kinds)
        others = tuple(b for b in seen if b != step.block)
        if action == "offset_pick":
            pick = recovery.offset_pick(step.block, pending[0].correction, len(pending) - 1)
        if replan is not None:
            stop = check(step, pick, replan)
        elif pick is not None:
            move_plan = moves_for(
                policy, step.block, step.target, pick, place_for(policy, step.block.kind, task, step.level),
                height, list(others), tower.park, grip_press_of(body),
            )
            stop = check(step, pick, move_plan)
        else:
            stop = check(step, *planned(
                policy, step.block, step.target, explore_mm, rng, height, step.level, others,
                task, tower.park, grip_press_of(body),
            ))
        if stop:
            return steps, placed, stop
        ep = attempt(
            body, policy, step.block, step.target, source, explore_mm, rng, truth=truth(), batch_id=batch_id,
            height=height, others=others, level=step.level, task=task, stack_id=stack_id, park=tower.park,
            pick_override=pick, move_override=replan,
        )
        if action:
            ep = replace(ep, retry_of=pending[-1].id, recovery=action)
        ep = label(ep)
        publish(with_images(ep, body.images(), body.camera_setups()))
        steps.append(ep)
        say(f"  {task} level {step.level} {step.block.kind}: {ep.outcome}")
        if ep.reward:
            placed, failures = stack.after(task, placed, step.block.kind), 0
            pending.clear()
        elif benchmark_recovery:
            pending.append(ep)
            if len(pending) > recovery.MAX_RETRIES:
                return steps, placed, f"recovery stopped: retry budget exhausted ({ep.outcome})"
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
                check=check, label=label, cancelled=cancelled, truth=truth,
            )
            episodes += steps
            if why:
                if not reset(why):
                    return episodes
                break
    return episodes
