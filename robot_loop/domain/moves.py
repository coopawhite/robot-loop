"""The six moves of one pick and place, and the exploration added to a correction.

Heights are millimetres of the cup lip above PR[21], the cup tip touching the sheet.
"""

import random

from robot_loop.domain.model import Block, Correction, Target

CUP_OFF, CUP_GRIP, CUP_LET_GO = 0, 1, 2
GRIP_PRESS_MM = 5.0
CARRY_CLEAR_MM = 25.0


def grip_height(block: Block) -> float:
    return max(0.0, block.top - GRIP_PRESS_MM)


def place_height(target: Target, height: float, press: float) -> float:
    """Where the cup lets go: the held block seated on the surface, less the policy's press."""
    return max(0.0, target.surface + height - press)


def carry_height(block: Block, others: list[Block], surface: float, height: float) -> float:
    """A cup height at which the held block clears where it rests, where it goes and every other block."""
    return max([surface, block.top - height, *(b.top for b in others)]) + height + CARRY_CLEAR_MM


def plan(
    block: Block, target: Target, height: float, pick: Correction, place: Correction, hover: float, carry: float
) -> list[tuple]:
    x, y, a = block.x + pick.dx, block.y + pick.dy, block.angle + pick.angle
    tx, ty, ta = target.x + place.dx, target.y + place.dy, target.angle + place.angle
    return [
        (x, y, grip_height(block) + hover, CUP_OFF, a),
        (x, y, grip_height(block), CUP_GRIP, a),
        (x, y, carry, CUP_GRIP, a),
        (tx, ty, carry, CUP_GRIP, ta),
        (tx, ty, place_height(target, height, place.press), CUP_LET_GO, ta),
        (tx, ty, carry, CUP_OFF, ta),
    ]


def explore(c: Correction, mm: float, rng: random.Random) -> Correction:
    if mm <= 0:
        return c
    return Correction(c.dx + rng.uniform(-mm, mm), c.dy + rng.uniform(-mm, mm), c.angle, c.press)
