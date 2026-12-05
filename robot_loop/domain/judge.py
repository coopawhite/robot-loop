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
