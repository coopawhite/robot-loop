"""Stack and unstack runs: one attempt per block until the tower stands or is taken down, cycles of both, and the
loop of a self-reset and a stack run that never waits for a person."""

import random
import uuid
from collections.abc import Callable
from dataclasses import replace

from robot_loop.application.attempt import (
    CameraLost,
    attempt,
    cup_of,
    planned,
    reseat_moves,
    reseated,
)
from robot_loop.domain import cell, reset, stack
from robot_loop.domain.bundle import Telemetry, with_images
from robot_loop.domain.model import Block, Correction, Episode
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
    reseats: int = 0,
    seen: list[Block] | None = None,
    unjudged: bool = False,
    trust: bool = False,
) -> tuple[list[Episode], tuple[str, ...], str]:
    """Runs one stack or unstack run from `placed`: its steps, the tower's kinds after it, and why it stopped early or ''.

    A stack step the looks can't plan comes from the remembered cell: the tower in `placed` and the loose blocks last seen.
    With `unjudged`, a step whose after-look loses the cameras isn't published, and the next look counts it as placed
    when the tower shows it.

    `check(step, correction, moves)` answers why the planned step must not move, or ''; `label(ep)` gives the episode
    as published; `cancelled()` raises to end the run before a step; `truth()` gives the true scene recorded with each step.
    With `reseats` above 0, a step onto a brick that the cup let go off its studs is not_seated, and a not_seated step
    is picked up and set down on the brick under it, where its step let it go, up to `reseats` more times.
    With `unjudged`, a step whose after-look loses the cameras isn't published, and the next look counts it as placed
    when the tower shows it.
    `seen` is what the cameras saw since the arm last moved; a step that moved looks again, and the next step plans from it.
    With `trust`, a stack step whose moves all arrived is placed for the run's tower whatever the judge says, the
    cameras only find the next loose brick, and the run ends on the first step with a move that didn't arrive."""
    stack_id, steps, failures, cell, pending = uuid.uuid4().hex, [], 0, (), ""
    while not stack.done(task, placed, tower.order):
        cancelled()
        step, note = None, ""
        for n in range(1 + RELOOKS if task == "stack" else 1):
            if seen is None or n:
                seen = body.look()
            cell = stack.remember(cell, seen, tower.spot)
            if pending and stack.tower_stands(seen, stack.after(task, placed, pending), tower.spot, tower.kinds):
                placed, failures = stack.after(task, placed, pending), 0
                say(f"  the unjudged {pending} stands on the tower")
            pending = ""
            if stack.done(task, placed, tower.order):
                return steps, placed, ""
            if task == "stack":
                step = stack.next_step(seen, placed, tower.order, tower.spot, tower.kinds, trust)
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
        clear = stack.clear_of(tower.order, tower.kinds, step.block.kind)
        stop = check(step, *planned(
            policy, step.block, step.target, explore_mm, rng, height, step.level, others, task, tower.park, cup_of(body), clear
        ))
        if stop:
            return steps, placed, stop
        under = stack.below(seen, step, task, steps, tower.kinds) if reseats else None
        try:
            ep = replace(attempt(
                body, policy, step.block, step.target, source, explore_mm, rng, truth=truth(), batch_id=batch_id,
                height=height, others=others, level=step.level, task=task, stack_id=stack_id, park=tower.park, clear=clear,
            ), note=note)
        except CameraLost as e:
            if not (unjudged and e.moved):
                raise
            cell, pending, failures, seen = stack.forget(cell, step.block), step.block.kind, failures + 1, None
            say(f"  {task} level {step.level} {step.block.kind}: unjudged, {e}")
            if failures >= max_failures:
                return steps, placed, f"{failures} steps in a row failed"
            continue
        ep = label(stack.on_studs(ep, under) if under else ep)
        cell = stack.forget(cell, step.block)
        publish(with_images(ep, body.images(), body.camera_setups()))
        start = len(steps)
        steps.append(ep)
        say(f"  {task} level {step.level} {step.block.kind}: {ep.outcome}")
        for n in range(reseats if under else 0):
            if ep.outcome != "not_seated" or stack.let_go(ep.moves) is None:
                break
            block, place = stack.reseat_step(ep, under, height)
            moves = reseat_moves(policy, block, step.target, place, height, list(others), tower.park, cup_of(body), clear)
            say(f"  reseat {n + 1} of {reseats}: the {block.kind} goes onto the brick under it at X {under.x:.1f} Y {under.y:.1f}")
            stop = check(stack.Step(block, step.target, step.level), Correction(), moves)
            if stop:
                return steps, placed, stop
            ep = label(stack.on_studs(reseated(body, ep, block, place, moves, height, truth()), under))
            publish(with_images(ep, body.images(), body.camera_setups()))
            steps.append(ep)
            say(f"  {task} level {step.level} {step.block.kind}, reseat {n + 1}: {ep.outcome}")
        seen = None if ep.outcome == "move_failed" else [Block(**b) for b in ep.seen]
        if trust and task == "stack":
            if not all(stack.arrived(e) for e in steps[start:]):
                return steps, placed, f"a move of the {step.block.kind} at level {step.level} didn't arrive"
            placed = stack.after(task, placed, step.block.kind)
        elif ep.reward:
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
    unjudged: bool = False,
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
                unjudged=unjudged,
            )
            seen = None
            episodes += steps
            if why:
                if not reset(why):
                    return episodes
                break
    return episodes


RESET_STEPS = 12  # steps one reset may take
BAD_RESETS = 5  # resets in a row that leave the cell unusable before the loop stops


def reset_run(
    body: Body,
    policy: Policy,
    tower: stack.Tower,
    area: reset.Area,
    source: str,
    publish: Callable[[Telemetry], None],
    rng: random.Random,
    note: str,
    batch_id: str = "",
    say=print,
    check=lambda step, correction, moves: "",
    label=lambda ep: ep,
    truth=lambda: None,
    seen: list[Block] | None = None,
    record: list[stack.Step] = (),
) -> tuple[list[Episode], list[Block] | None, list[stack.Step]]:
    """Moves each brick out of place, highest first, to a random clear place: the reset steps, each noted `note`, the
    last look, and the bricks of `record` still on the stack spot.

    `record` is the tower the last stack run left, bottom up; its bricks come off first, top first and blind, gripped
    where their step let them go, whatever the cameras see. The reset ends, leaving the rest of the record, when one of
    them can't move or isn't placed, so it never grips a lower level under a recorded brick. A step `check` refuses
    leaves its brick where it is for the next one; the last look is None after a failed move."""
    steps, skip, pending = [], 0, list(record)
    for _ in range(RESET_STEPS):
        if seen is None:
            seen = body.look()
        if pending:
            step = reset.blind(pending[-1], seen, tower, area, rng)
            if step is None:
                say(f"  reset finds no clear place for the recorded {pending[-1].block.kind} at level {pending[-1].level}")
                return steps, seen, pending
            block = reset.uncorrected(step.block, policy.correction(step.block))
        else:
            step = reset.next_move(seen, tower, area, rng, skip)
            if step is None:
                for b in reset.out_of_place(seen, tower)[skip:]:
                    say(f"  reset finds no clear place for the {b.kind} at X {b.x:.0f} Y {b.y:.0f}")
                break
            block = step.block
        height = stack.body_height(step.block.kind, tower.kinds)
        others = tuple(b for b in seen if b != step.block) + tuple(s.block for s in pending[:-1])
        clear = stack.clear_of(tower.order, tower.kinds, step.block.kind)
        _, moves = planned(
            policy, block, step.target, 0.0, rng, height, step.level, others, "reset", tower.park, cup_of(body), clear
        )
        stop = check(step, Correction(), moves)
        if stop:
            say(f"  reset leaves the {step.block.kind} at X {step.block.x:.0f} Y {step.block.y:.0f}: {stop}")
            if pending:
                return steps, seen, pending
            skip += 1
            continue
        ep = attempt(
            body, policy, block, step.target, source, rng=rng, truth=truth(), batch_id=batch_id,
            height=height, others=others, level=step.level, task="reset", park=tower.park, clear=clear,
        )
        ep = label(replace(ep, note=f"{note} blind" if pending else note))
        publish(with_images(ep, body.images(), body.camera_setups()))
        steps.append(ep)
        say(f"  reset {'recorded ' if pending else ''}{step.block.kind} from level {step.level} to X {step.target.x:.0f}"
            f" Y {step.target.y:.0f}: {ep.outcome}")
        seen, skip = (None if ep.outcome == "move_failed" else [Block(**b) for b in ep.seen]), 0
        if pending and ep.outcome != "placed":
            return steps, seen, pending
        pending = pending[:-1]
    return steps, seen, pending


def run_forever(
    body: Body,
    policy: Policy,
    tower: stack.Tower,
    area: reset.Area,
    source: str,
    publish: Callable[[Telemetry], None],
    rng: random.Random,
    explore_mm: float = 0.0,
    batch_id: str = "",
    say=print,
    check=lambda step, correction, moves: "",
    label=lambda ep: ep,
    stopped=lambda: False,
    truth=lambda: None,
    reseats: int = 0,
    cycles: int | None = None,
) -> tuple[list[Episode], str]:
    """Resets the cell from whatever the cameras see, then runs a stack run, `cycles` times or until `stopped()`: the
    steps, and why the loop stopped early or ''.

    Each reset draws its own seed from `rng` and notes it on its steps, and takes off first, blind and top first, every
    brick the stack run before it recorded on the stack spot; each stack run trusts its own record of the tower. The
    loop stops early when BAD_RESETS resets in a row leave a cell that a stack run can't start from."""
    episodes, bad, done, seen, record = [], 0, 0, None, []
    while not stopped() and (cycles is None or done < cycles):
        seed = rng.randrange(2**32)
        say(f"\nReset, seed {seed}")
        steps, seen, record = reset_run(
            body, policy, tower, area, source, publish, random.Random(seed), f"reset seed {seed}", batch_id, say,
            check=check, label=label, truth=truth, seen=seen, record=record,
        )
        episodes = episodes + steps
        if seen is None:
            seen = body.look()
        problems = [f"The record still holds the {s.block.kind} at level {s.level} on the stack spot" for s in record]
        if problems := problems or cell.problems(seen, tower, "stack"):
            bad += 1
            for problem in problems:
                say(f"  {problem}")
            say(f"  The cell isn't ready after reset {bad} of {BAD_RESETS} in a row.")
            if bad >= BAD_RESETS:
                return episodes, f"{bad} resets in a row left the cell unusable"
            continue
        bad = 0
        say(f"\nStack run {done + 1}" + (f" of {cycles}" if cycles else ""))
        steps, placed, why = stack_run(
            body, policy, tower, "stack", (), source, publish, rng, explore_mm, batch_id, say,
            check=check, label=label, truth=truth, reseats=reseats, seen=seen, trust=True,
        )
        episodes, record = episodes + steps, reset.stacked(steps, tower.kinds)
        done, seen = done + 1, None
        say(f"  Stack run {'built the tower' if not why else 'ended: ' + why}, tower {list(placed)}.")
    return episodes, ""
