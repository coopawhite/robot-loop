"""One pick-and-place attempt through any body."""

import random
import uuid
from dataclasses import asdict, replace
from datetime import UTC, datetime

from robot_loop.domain.judge import judge
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import (
    DEFAULT_CUP,
    Cup,
    carry_height,
    explore,
    parked,
    plan,
    reseat,
)
from robot_loop.domain.policy import Policy
from robot_loop.domain.stack import RESEAT_NOTE
from robot_loop.ports import Body


class CameraLost(Exception):
    """A camera stayed without a picture of the sheet, so the run stops; `moved` says whether the arm moved since the last look."""

    def __init__(self, message: str, moved: bool):
        super().__init__(message)
        self.moved = moved


def cup_of(body) -> Cup:
    """The body's own cup, with its grip press, hold and push, or the default one."""
    return getattr(body, "cup", DEFAULT_CUP)


def now() -> str:
    return datetime.now(UTC).isoformat()


def move_row(to, answer, sent_at, done_at, state=None) -> dict:
    """One recorded move: where it was sent, the answer, and the client's phase when it has one."""
    row = {"to": [round(v, 2) for v in to], "answer": str(answer), "sent_at": sent_at, "done_at": done_at}
    phase = getattr(answer, "phase", "")
    if phase:
        row["phase"] = phase
    if state is not None:
        row["state"] = state
    return row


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
    cup: Cup = DEFAULT_CUP,
    clear: float = 0.0,
) -> list[tuple]:
    moves = plan(
        block,
        target,
        height,
        pick,
        place,
        policy.hover_mm,
        carry_height(block, others, target.surface, height, clear),
        policy.seat_mm,
        cup,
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
    cup: Cup = DEFAULT_CUP,
    clear: float = 0.0,
) -> tuple[Correction, list[tuple]]:
    """The pick correction and moves `attempt` will use, found by replaying its random draw on a copy of the generator."""
    probe = random.Random()
    probe.setstate(rng.getstate())
    c = explore(policy.correction(block), explore_mm, probe)
    place = place_for(policy, block.kind, task, level)
    return c, moves_for(policy, block, target, c, place, block.top if height is None else height, list(others), park, cup, clear)


def run_moves(body: Body, steps: list[tuple]) -> tuple[list[dict], str | None, list[Block]]:
    """Sends the moves until one doesn't arrive, then looks: the moves as recorded, move_failed or None, and what was seen."""
    moves, outcome = [], None
    for step in steps:
        sent_at = now()
        answer = body.move(*step)
        moves.append(move_row(step, answer, sent_at, now(), body.state()))
        if not answer.startswith("arrived"):
            outcome = "move_failed"
            break
    try:
        seen = body.look()
    except CameraLost:
        if outcome is None:
            raise
        seen = []
    return moves, outcome, seen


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
    clear: float = 0.0,
) -> Episode:
    """`height` is the block's body height, which is its top when it stands on the plate, and `clear` the highest top
    the bricks it doesn't pick could make."""
    rng = rng or random.Random()
    height = block.top if height is None else height
    started = now()
    correction = explore(policy.correction(block), explore_mm, rng)
    place = place_for(policy, block.kind, task, level)
    before = body.snapshot()
    moves, outcome, seen = run_moves(
        body, moves_for(policy, block, target, correction, place, height, list(others), park, cup_of(body), clear)
    )
    if outcome is None:
        outcome = judge(block, target, seen, height)
        if outcome == "dropped" and task == "stack" and source == "robot":
            again = body.look()
            again_outcome = judge(block, target, again, height)
            if again_outcome == "placed":
                seen, outcome = again, again_outcome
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
        cup=asdict(cup_of(body)),
    )


def reseat_moves(
    policy: Policy,
    block: Block,
    target: Target,
    place: Correction,
    height: float,
    others: list[Block],
    park: tuple[float, float, float] | None = None,
    cup: Cup = DEFAULT_CUP,
    clear: float = 0.0,
) -> list[tuple]:
    carry = carry_height(block, others, target.surface, height, clear)
    return parked(reseat(block, target, height, place, policy.hover_mm, carry, policy.seat_mm, cup), park)


def reseated(
    body: Body, ep: Episode, block: Block, place: Correction, steps: list[tuple], height: float, truth: dict | None = None
) -> Episode:
    """Runs a reseat's moves as a new attempt of the same step, with no pick correction and a note naming the one it reseats."""
    started, before = now(), body.snapshot()
    moves, outcome, seen = run_moves(body, steps)
    return replace(
        ep,
        id=uuid.uuid4().hex,
        time=started,
        block=block,
        correction=Correction(),
        place=place,
        outcome=outcome or judge(block, ep.target, seen, height),
        moves=moves,
        before_image=before,
        after_image=body.snapshot(),
        truth=truth,
        cause="",
        labelled_by="judge",
        note=f"{RESEAT_NOTE}{ep.id}",
        ended_at=now(),
        seen=[asdict(b) for b in seen],
    )
