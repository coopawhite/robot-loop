"""One pick-and-place attempt through any body."""

import random
import uuid
from dataclasses import asdict
from datetime import UTC, datetime

from robot_loop.domain.judge import judge
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import PICK_HOVER, carry_height, explore, plan
from robot_loop.domain.policy import Policy
from robot_loop.domain.servo import (
    NUDGE,
    Decision,
    Settings,
    decide,
    place_aim,
    shift,
    stages,
)
from robot_loop.ports import Body


def now() -> str:
    return datetime.now(UTC).isoformat()


def moves_for(
    policy: Policy, block: Block, target: Target, pick: Correction, height: float, level: int, others: list[Block]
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
) -> tuple[Correction, list[tuple]]:
    """The pick correction and moves `attempt` will use, found by replaying its random draw on a copy of the generator."""
    probe = random.Random()
    probe.setstate(rng.getstate())
    c = explore(policy.correction(block), explore_mm, probe)
    return c, moves_for(policy, block, target, c, block.top if height is None else height, level, list(others))


def send(body: Body, step: tuple, moves: list[dict], **extra) -> str:
    """Sends one move and records it with the arm's state after it."""
    sent_at = now()
    answer = body.move(*step)
    moves.append({"to": [round(v, 2) for v in step], "answer": answer, "sent_at": sent_at, "done_at": now(),
                  "state": body.state(), **extra})
    return answer


def look_record(stage: str, i: int, cup, aim: tuple[float, float], d: Decision) -> dict:
    return {
        "stage": stage, "look": i, "at": now(), "aim": [round(v, 2) for v in aim],
        "cup": None if cup is None else [round(cup.x, 2), round(cup.y, 2)],
        "yaw": None if cup is None or cup.yaw is None else round(cup.yaw, 2),
        "how": "" if cup is None else cup.how,
        "error": None if d.error is None else round(d.error, 2),
        "verdict": d.verdict, "nudge": [round(d.dx, 2), round(d.dy, 2)], "reason": d.reason,
    }


def hover(
    body: Body, settings: Settings, stage: str, step: tuple, aim: tuple[float, float], moves: list[dict], looks: list[dict]
) -> tuple[tuple[float, float], tuple[float, float] | None, str]:
    """Looks and nudges the cup at one hover until the rule stops: the total nudge, the cup's last offset from
    its aim when no move followed that look, and the answer of the last nudge."""
    nudges, errors, x, y = [], [], step[0], step[1]
    while True:
        cup = body.cup_seen()
        d = decide(cup, aim, nudges, errors, settings)
        looks.append(look_record(stage, len(errors), cup, aim, d))
        if d.verdict != NUDGE:
            residual = None if cup is None else (aim[0] - cup.x, aim[1] - cup.y)
            return (x - step[0], y - step[1]), residual, "arrived"
        x, y = x + d.dx, y + d.dy
        answer = send(body, (x, y, *step[2:]), moves, servo=stage)
        if answer != "arrived":
            return (x - step[0], y - step[1]), None, answer
        nudges.append((d.dx, d.dy))
        errors.append(d.error)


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
    servo: Settings | None = None,
    under: Block | None = None,
) -> Episode:
    """`height` is the block's body height, which is its top when it stands on the plate. With `servo`, the cameras
    correct the cup at the pick hover over the block and at the place hover over `under`, or the target without it."""
    rng = rng or random.Random()
    height = block.top if height is None else height
    started = now()
    correction = explore(policy.correction(block), explore_mm, rng)
    place = policy.place(block.kind, level)
    before = body.snapshot()
    steps = moves_for(policy, block, target, correction, height, level, list(others))
    base = (under.x, under.y) if under else (target.x, target.y)
    aims = {"pick": (block.x, block.y), "place": (base[0] + place.dx, base[1] + place.dy)}
    hovers = stages(len(steps)) if servo else {}
    moves, looks, outcome, grip = [], [], None, None
    for i in range(len(steps)):
        answer = send(body, steps[i], moves)
        if answer == "arrived" and i in hovers:
            stage, end = hovers[i]
            aim = place_aim(aims[stage], grip, steps[i][4] - steps[PICK_HOVER][4]) if stage == "place" else aims[stage]
            (dx, dy), residual, answer = hover(body, servo, stage, steps[i], aim, moves, looks)
            steps = shift(steps, i + 1, end, dx, dy)
            grip = residual if stage == "pick" else grip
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
        servo=looks,
    )
