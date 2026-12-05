"""One pick-and-place attempt through any body."""

import random
import uuid
from dataclasses import asdict
from datetime import UTC, datetime
from typing import Literal

from robot_loop.domain.judge import judge
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import (
    CUP_OFF,
    GRIP_PRESS_MM,
    carry_height,
    explore,
    parked,
    plan,
)
from robot_loop.domain.policy import Policy
from robot_loop.ports import Body, GripSignal


class CameraLost(Exception):
    """A camera stayed without a picture of the sheet, so the run stops; `moved` says whether the arm moved since the last look."""

    def __init__(self, message: str, moved: bool):
        super().__init__(message)
        self.moved = moved


def grip_press_of(body) -> float:
    """How far the body's cup presses into a block's top to grip it: its own `grip_press_mm`, or the default."""
    return getattr(body, "grip_press_mm", GRIP_PRESS_MM)


def now() -> str:
    return datetime.now(UTC).isoformat()


def place_for(policy: Policy, kind: str, task: str, level: int) -> Correction:
    """The place correction for a step: a stack step's level, and level 0 for every block set down on the plate."""
    return policy.place(kind, level if task == "stack" else 0)


def moves_for(
    policy: Policy,
    block: Block,
    target: Target,
    pick: Correction,
    place: Correction,
    height: float,
    others: list[Block],
    park: tuple[float, float, float] | None = None,
    grip_press: float = GRIP_PRESS_MM,
) -> list[tuple]:
    moves = plan(
        block,
        target,
        height,
        pick,
        place,
        policy.hover_mm,
        carry_height(block, others, target.surface, height),
        policy.seat_mm,
        grip_press,
    )
    return parked(moves, park)


def planned(
    policy: Policy,
    block: Block,
    target: Target,
    explore_mm: float,
    rng: random.Random,
    height: float | None = None,
    level: int = 0,
    others: tuple[Block, ...] = (),
    task: str = "place",
    park: tuple[float, float, float] | None = None,
    grip_press: float = GRIP_PRESS_MM,
) -> tuple[Correction, list[tuple]]:
    """The pick correction and moves `attempt` will use, found by replaying its random draw on a copy of the generator."""
    probe = random.Random()
    probe.setstate(rng.getstate())
    c = explore(policy.correction(block), explore_mm, probe)
    place = place_for(policy, block.kind, task, level)
    return c, moves_for(policy, block, target, c, place, block.top if height is None else height, list(others), park, grip_press)


def attempt(
    body: Body,
    policy: Policy,
    block: Block,
    target: Target,
    source: str,
    explore_mm: float = 0.0,
    rng: random.Random | None = None,
    truth: dict | None = None,
    batch_id: str = "",
    height: float | None = None,
    others: tuple[Block, ...] = (),
    level: int = 0,
    task: str = "place",
    stack_id: str = "",
    park: tuple[float, float, float] | None = None,
    grip_check: Literal["off", "signal", "vision"] = "off",
) -> Episode:
    """`height` is the block's body height, which is its top when it stands on the plate."""
    rng = rng or random.Random()
    height = block.top if height is None else height
    started = now()
    correction = explore(policy.correction(block), explore_mm, rng)
    place = place_for(policy, block.kind, task, level)
    before = body.snapshot()
    moves, outcome = [], None
    plan_steps = moves_for(policy, block, target, correction, place, height, list(others), park, grip_press_of(body))
    signal = body if grip_check == "signal" and isinstance(body, GripSignal) else None

    def send(step):
        sent_at = now()
        answer = body.move(*step)
        moves.append({"to": [round(v, 2) for v in step], "answer": answer, "sent_at": sent_at, "done_at": now(),
                      "state": body.state()})
        return answer

    for index, step in enumerate(plan_steps):
        if send(step) != "arrived":
            outcome = "move_failed"
            break
        if grip_check == "off" or index not in (2, 3):
            continue
        held = signal.holding() if signal is not None else None
        if index == 3 and held is None:
            try:
                on_table = any(
                    (candidate.kind, candidate.colour) == (block.kind, block.colour)
                    for candidate in body.look()
                )
            except CameraLost:
                on_table = True
            held = not on_table
        if held is False:
            moves[-1]["grip_check"] = "missed_grasp" if index == 2 else "dropped"
            outcome = "not_lifted" if index == 2 else "dropped"
            x, y, z, _, angle = plan_steps[3]
            if send((x, y, z, CUP_OFF, angle)) != "arrived" or park is not None and send(plan_steps[-1]) != "arrived":
                outcome = "move_failed"
            break
    try:
        seen = body.look()
    except CameraLost:
        if outcome is None:
            raise
        seen = []
    if outcome is None:
        outcome = judge(block, target, seen, height)
    after = body.snapshot()
    return Episode(
        id=uuid.uuid4().hex,
        source=source,
        policy_version=policy.version,
        time=started,
        block=block,
        target=target,
        correction=correction,
        place=place,
        outcome=outcome,
        moves=moves,
        before_image=before,
        after_image=after,
        truth=truth,
        batch_id=batch_id,
        ended_at=now(),
        seen=[asdict(b) for b in seen],
        task=task,
        level=level,
        stack_id=stack_id,
    )
