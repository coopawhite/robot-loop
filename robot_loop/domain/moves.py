"""The moves of one pick and place, and the exploration added to a correction.

Heights are millimetres of the cup lip above PR[21], the cup tip touching the sheet.
"""

import math
import random

from robot_loop.domain.model import Block, Correction, Target

CUP_OFF, CUP_GRIP, CUP_LET_GO = 0, 1, 2
GRIP_PRESS_MM = 5.0
CARRY_CLEAR_MM = 25.0
STUD_MM = 6.8  # every challenge brick's studs, from the CAD
DROP_CLEAR_MM = 1.0  # how far above the stud tips below it a held brick is let go
CUP_OFFSET_MM = (4.2, 4.9)  # how far the cup tip sits off the flange axis, by the fits on #58


def cup_offset(rng: random.Random) -> tuple[float, float]:
    """A cup tip off the flange axis by as much as the arm's, in a random direction, at wrist angle 0."""
    size, turn = rng.uniform(*CUP_OFFSET_MM), rng.uniform(0, 2 * math.pi)
    return size * math.cos(turn), size * math.sin(turn)


def turned(offset: tuple[float, float], angle: float) -> tuple[float, float]:
    """The cup tip's offset from the flange axis at a wrist angle in degrees, from its offset at angle 0: it turns with the wrist."""
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    return c * offset[0] - s * offset[1], s * offset[0] + c * offset[1]


def grip_height(block: Block, press: float = GRIP_PRESS_MM) -> float:
    return max(0.0, block.top - press)


def place_height(target: Target, height: float, press: float) -> float:
    """Where the cup lets go: the held block seated on the surface, less the policy's press."""
    return max(0.0, target.surface + height - press)


def drop_height(target: Target) -> float:
    """How far above its place height the cup lets a brick go: just clear of the studs when it lands on a brick."""
    return STUD_MM + DROP_CLEAR_MM if target.surface > 0 else 0.0


def carry_height(block: Block, others: list[Block], surface: float, height: float) -> float:
    """A cup height at which the held block clears where it rests, where it goes and every other block."""
    return max([surface, block.top - height, *(b.top for b in others)]) + height + CARRY_CLEAR_MM


def wrist(angle: float) -> float:
    """The same 2x4 heading within -90 to 90 degrees, turning it by 180 where needed."""
    return (angle + 90.0) % 180.0 - 90.0


def plan(
    block: Block,
    target: Target,
    height: float,
    pick: Correction,
    place: Correction,
    hover: float,
    carry: float,
    seat: float = 0.0,
    grip_press: float = GRIP_PRESS_MM,
) -> list[tuple]:
    """Rise to carry height, pick `grip_press` into the block's top, carry, and let go clear of any studs below.

    The empty cup then pushes the block `seat` below its place height, when it was dropped or `seat` is above 0."""
    x, y, a = block.x + pick.dx, block.y + pick.dy, wrist(block.angle + pick.angle)
    tx, ty, ta = target.x + place.dx, target.y + place.dy, wrist(target.angle + place.angle)
    above = grip_height(block, grip_press) + hover
    placed_at = place_height(target, height, place.press)
    drop = drop_height(target)
    pushed = [(tx, ty, max(0.0, placed_at - seat), CUP_OFF, ta)] if seat > 0 or drop > 0 else []
    return [
        (x, y, max(carry, above), CUP_OFF, a),
        (x, y, above, CUP_OFF, a),
        (x, y, grip_height(block, grip_press), CUP_GRIP, a),
        (x, y, carry, CUP_GRIP, a),
        (tx, ty, carry, CUP_GRIP, ta),
        (tx, ty, placed_at + drop, CUP_LET_GO, ta),
        *pushed,
        (tx, ty, carry, CUP_OFF, ta),
    ]


def parked(moves: list[tuple], park: tuple[float, float, float] | None) -> list[tuple]:
    """The moves, then the empty cup to the park pose, raised to the last move's height when the park is lower."""
    if park is None:
        return moves
    x, y, height = park
    *_, last_height, _, angle = moves[-1]
    return [*moves, (x, y, max(height, last_height), CUP_OFF, angle)]


def explore(c: Correction, mm: float, rng: random.Random) -> Correction:
    if mm <= 0:
        return c
    return Correction(c.dx + rng.uniform(-mm, mm), c.dy + rng.uniform(-mm, mm), c.angle, c.press)
