"""The six moves of one pick and place, and the exploration added to a correction."""

import random

from robot_loop.domain.model import Block, Correction, Target

CUP_OFF, CUP_GRIP, CUP_LET_GO = 0, 1, 2
TAUGHT_BLOCK_MM = 30.0  # PR[21] is taught with the cup pressed onto a 30 mm block
PRESS_MM = 5.0
CARRY_MM = 140.0


def grip_height(block: Block) -> float:
    return max(0.0, block.top - TAUGHT_BLOCK_MM - PRESS_MM)


def place_height(block: Block) -> float:
    return max(0.0, block.top - TAUGHT_BLOCK_MM + 2.0)


def plan(block: Block, target: Target, c: Correction, hover: float) -> list[tuple]:
    x, y, a = block.x + c.dx, block.y + c.dy, block.angle + c.angle
    return [
        (x, y, grip_height(block) + hover, CUP_OFF, a),
        (x, y, grip_height(block), CUP_GRIP, a),
        (x, y, CARRY_MM, CUP_GRIP, a),
        (target.x, target.y, CARRY_MM, CUP_GRIP, target.angle),
        (target.x, target.y, place_height(block), CUP_LET_GO, target.angle),
        (target.x, target.y, CARRY_MM, CUP_OFF, target.angle),
    ]


def explore(c: Correction, mm: float, rng: random.Random) -> Correction:
    if mm <= 0:
        return c
    return Correction(c.dx + rng.uniform(-mm, mm), c.dy + rng.uniform(-mm, mm), c.angle)
