"""Decides a step's outcome from what the cameras see afterwards."""

import math

from robot_loop.domain.model import Block, Target

PLACED_MM = 10.0
MOVED_MM = 15.0
SEATED_MM = 5.0


def judge(before: Block, target: Target, after: list[Block], height: float) -> str:
    """Placed when the block sits on the target with its top at the surface plus its body height."""
    same = [b for b in after if b.colour == before.colour and b.kind == before.kind]
    if not same:
        return "dropped"
    block = min(same, key=lambda b: math.dist((b.x, b.y), (target.x, target.y)))
    if math.dist((block.x, block.y), (target.x, target.y)) <= PLACED_MM:
        off = block.top - (target.surface + height)
        if off > SEATED_MM:
            return "not_seated"
        if off >= -SEATED_MM:
            return "placed"
    if any(math.dist((b.x, b.y), (before.x, before.y)) <= MOVED_MM for b in same):
        return "not_lifted"
    return "dropped"


LIKELY_CAUSE = {"not_lifted": "seal_fail", "dropped": "drop_in_carry", "not_seated": "place_offset"}


def suggest_cause(outcome: str, move_cause: str) -> str:
    """The cause to offer for a step's outcome: none when placed, the moves' own cause when they gave one, else the likely one."""
    if outcome == "placed":
        return ""
    return move_cause or LIKELY_CAUSE.get(outcome, "unknown")
