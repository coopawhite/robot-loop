"""One pick-and-place attempt through any body."""

import random
import uuid
from dataclasses import asdict
from datetime import UTC, datetime

from robot_loop.domain.judge import judge
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import carry_height, explore, plan
from robot_loop.domain.policy import Policy
from robot_loop.ports import Body


def now() -> str:
    return datetime.now(UTC).isoformat()


def moves_for(
    policy: Policy,
    block: Block,
    target: Target,
    pick: Correction,
    height: float,
    level: int,
    others: list[Block],
    park: tuple[float, float, float, float] | None = None,
) -> list[tuple]:
    return plan(
        block,
        target,
        height,
        pick,
        policy.place(block.kind, level),
        policy.hover_mm,
        carry_height(block, others, target.surface, height),
        policy.seat_mm,
        park,
    )


def planned(
    policy: Policy,
    block: Block,
    target: Target,
    explore_mm: float,
    rng: random.Random,
    height: float | None = None,
    level: int = 0,
    others: tuple[Block, ...] = (),
    park: tuple[float, float, float, float] | None = None,
) -> tuple[Correction, list[tuple]]:
    """The pick correction and moves `attempt` will use, found by replaying its random draw on a copy of the generator."""
    probe = random.Random()
    probe.setstate(rng.getstate())
    c = explore(policy.correction(block), explore_mm, probe)
    return c, moves_for(policy, block, target, c, block.top if height is None else height, level, list(others), park)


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
    park: tuple[float, float, float, float] | None = None,
) -> Episode:
    """`height` is the block's body height, which is its top when it stands on the plate; `park` is where the cup
    waits, clear of the cameras, while they judge the place."""
    rng = rng or random.Random()
    height = block.top if height is None else height
    started = now()
    correction = explore(policy.correction(block), explore_mm, rng)
    place = policy.place(block.kind, level)
    before = body.snapshot()
    moves, outcome = [], None
    for step in moves_for(policy, block, target, correction, height, level, list(others), park):
        sent_at = now()
        answer = body.move(*step)
        moves.append({"to": [round(v, 2) for v in step], "answer": answer, "sent_at": sent_at, "done_at": now(),
                      "state": body.state()})
        if answer != "arrived":
            outcome = "move_failed"
            break
    seen = body.look()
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
