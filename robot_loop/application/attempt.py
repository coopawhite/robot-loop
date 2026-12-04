"""One pick-and-place attempt through any body."""

import random
import uuid
from dataclasses import asdict
from datetime import UTC, datetime

from robot_loop.domain.judge import judge
from robot_loop.domain.model import Block, Episode, Target
from robot_loop.domain.moves import explore, plan
from robot_loop.domain.policy import Policy
from robot_loop.ports import Body


def now() -> str:
    return datetime.now(UTC).isoformat()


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
) -> Episode:
    rng = rng or random.Random()
    started = now()
    correction = explore(policy.correction(block), explore_mm, rng)
    before = body.snapshot()
    moves, outcome = [], None
    for step in plan(block, target, correction, policy.hover_mm):
        sent_at = now()
        answer = body.move(*step)
        moves.append({"to": [round(v, 2) for v in step], "answer": answer, "sent_at": sent_at, "done_at": now(),
                      "state": body.state()})
        if answer != "arrived":
            outcome = "move_failed"
            break
    seen = body.look()
    if outcome is None:
        outcome = judge(block, target, seen, expected_top=block.top)
    after = body.snapshot()
    return Episode(
        id=uuid.uuid4().hex,
        source=source,
        policy_version=policy.version,
        time=started,
        block=block,
        target=target,
        correction=correction,
        outcome=outcome,
        moves=moves,
        before_image=before,
        after_image=after,
        truth=truth,
        batch_id=batch_id,
        ended_at=now(),
        seen=[asdict(b) for b in seen],
    )
