"""The moves of one pick and place, and the exploration added to a correction.

Heights are millimetres of the cup lip above PR[21], the cup tip touching the sheet.
"""

import random

from robot_loop.domain.model import Block, Correction, Target

CUP_OFF, CUP_GRIP, CUP_LET_GO = 0, 1, 2
GRIP_PRESS_MM = 5.0
CARRY_CLEAR_MM = 25.0
STUD_MM = 6.8  # every challenge brick's studs, from the CAD
DROP_CLEAR_MM = 1.0  # how far above the stud tips below it a held brick is let go
TURN_HEIGHT_MM = 200.0
TURN_MAX_DEG = 30.0


def grip_height(block: Block) -> float:
    return max(0.0, block.top - GRIP_PRESS_MM)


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
) -> list[tuple]:
    """Come over the block no lower than TURN_HEIGHT_MM, pick, carry, let go clear of any studs below, and rise to it again.

    A carry that turns the wrist more than TURN_MAX_DEG rises to TURN_HEIGHT_MM first, so the wrist only turns that high.
    The empty cup pushes the block `seat` below its place height, when it was dropped or `seat` is above 0."""
    x, y, a = block.x + pick.dx, block.y + pick.dy, wrist(block.angle + pick.angle)
    tx, ty, ta = target.x + place.dx, target.y + place.dy, wrist(target.angle + place.angle)
    above = grip_height(block) + hover
    placed_at = place_height(target, height, place.press)
    drop = drop_height(target)
    turn_safe = max(carry, TURN_HEIGHT_MM)
    lift = turn_safe if abs(ta - a) > TURN_MAX_DEG else carry
    pushed = [(tx, ty, max(0.0, placed_at - seat), CUP_OFF, ta)] if seat > 0 or drop > 0 else []
    return [
        (x, y, max(turn_safe, above), CUP_OFF, a),
        (x, y, above, CUP_OFF, a),
        (x, y, grip_height(block), CUP_GRIP, a),
        (x, y, lift, CUP_GRIP, a),
        (tx, ty, lift, CUP_GRIP, ta),
        (tx, ty, placed_at + drop, CUP_LET_GO, ta),
        *pushed,
        (tx, ty, turn_safe, CUP_OFF, ta),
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
