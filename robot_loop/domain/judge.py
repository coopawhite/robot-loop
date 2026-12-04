"""Decides an attempt's outcome from what the cameras see afterwards."""

import math

from robot_loop.domain.model import Block, Target

PLACED_MM = 10.0
MOVED_MM = 15.0
SEATED_MM = 5.0


def judge(
    before: Block, target: Target, after: list[Block], expected_top: float
) -> str:
    same = [b for b in after if b.colour == before.colour and b.kind == before.kind]
    if not same:
        return "dropped"
    block = min(same, key=lambda b: math.dist((b.x, b.y), (target.x, target.y)))
    if math.dist((block.x, block.y), (target.x, target.y)) <= PLACED_MM:
        return "placed" if abs(block.top - expected_top) <= SEATED_MM else "not_seated"
    if math.dist((block.x, block.y), (before.x, before.y)) <= MOVED_MM:
        return "not_lifted"
    return "dropped"
