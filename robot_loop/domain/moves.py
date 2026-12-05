"""The moves of one pick and place, and the exploration added to a correction.

Heights are millimetres of the cup lip above PR[21], the cup tip touching the sheet.
"""

import random
from dataclasses import dataclass

from robot_loop.domain.model import Block, Correction, Target

CUP_OFF, CUP_GRIP, CUP_LET_GO = 0, 1, 2
GRIP_PRESS_MM = 5.0
CARRY_CLEAR_MM = 25.0
STUD_MM = 6.8  # every challenge brick's studs, from the CAD
STUD_CAPTURE_MM = 4.75  # the chamfer pulls a brick onto the studs from this far, CAD stacking.self_align_capture_mm
DROP_CLEAR_MM = 1.0  # how far above what it lands on a held brick's bottom is let go
SEAT_THROUGH_MM = STUD_MM + DROP_CLEAR_MM  # how far below the place height the empty cup drives a brick off the studs
RESEAT_LIFT_MM = 10.0  # how far a brick gripped on its studs rises before it moves over the brick below


@dataclass(frozen=True)
class Cup:
    """The suction cup on its sprung plunger, in mm: how far it presses into a top to grip, how far above the cup
    height a held brick's top rides, and how far below a brick's seated top the empty cup pushes it."""

    grip_press: float = GRIP_PRESS_MM
    hold: float = 0.0
    push: float = 0.0


DEFAULT_CUP = Cup()


def grip_height(block: Block, press: float = GRIP_PRESS_MM) -> float:
    return max(0.0, block.top - press)


def place_height(target: Target, height: float, press: float) -> float:
    """The cup height at the held block's seated top, less the policy's press."""
    return max(0.0, target.surface + height - press)


def drop_height(target: Target) -> float:
    """How far above its seated height a brick's bottom is let go when it lands on a brick: just clear of the studs."""
    return STUD_MM + DROP_CLEAR_MM if target.surface > 0 else 0.0


def seats(offset_mm: float) -> bool:
    """A brick the cup pushes home seats when its centre is within the stud capture of the brick below."""
    return offset_mm <= STUD_CAPTURE_MM


def let_go_height(target: Target, height: float, press: float, cup: Cup) -> float:
    """Where the cup lets go: the held brick's bottom DROP_CLEAR_MM above the plate or above the stud tips below it."""
    landing = drop_height(target) if target.surface > 0 else DROP_CLEAR_MM
    return max(0.0, place_height(target, height, press) + landing - cup.hold)


def push_height(target: Target, height: float, press: float, seat: float, cup: Cup) -> float:
    """Where the empty cup pushes the let-go brick down to: its seated top less the policy's seat and the cup's push,
    and, on a brick, another stud plus 1 mm so a brick left on the studs is driven down over them."""
    through = SEAT_THROUGH_MM if target.surface > 0 else 0.0
    return max(0.0, place_height(target, height, press) - seat - cup.push - through)


def carry_height(block: Block, others: list[Block], surface: float, height: float, clear: float = 0.0) -> float:
    """A cup height at which the held block clears where it rests, where it goes, every other block seen and `clear`,
    the highest top the bricks it doesn't hold could make."""
    return max([surface, block.top - height, clear, *(b.top for b in others)]) + height + CARRY_CLEAR_MM


def wrist(angle: float) -> float:
    """The same 2x4 heading within -90 to 90 degrees, turning it by 180 where needed."""
    return (angle + 90.0) % 180.0 - 90.0


def set_down(
    tx: float, ty: float, ta: float, target: Target, height: float, place: Correction, carry: float, seat: float, cup: Cup
) -> list[tuple]:
    """Lower the held brick to its let-go height and hold it there, let go, push it when it landed on a brick or
    `seat` is above 0, and rise to the carry height."""
    let_go = let_go_height(target, height, place.press, cup)
    pushed = (
        [(tx, ty, push_height(target, height, place.press, seat, cup), CUP_OFF, ta)]
        if seat > 0 or target.surface > 0
        else []
    )
    return [
        (tx, ty, let_go, CUP_GRIP, ta),
        (tx, ty, let_go, CUP_LET_GO, ta),
        *pushed,
        (tx, ty, carry, CUP_OFF, ta),
    ]


def plan(
    block: Block,
    target: Target,
    height: float,
    pick: Correction,
    place: Correction,
    hover: float,
    carry: float,
    seat: float = 0.0,
    cup: Cup = DEFAULT_CUP,
) -> list[tuple]:
    """Rise to carry height, pick `cup.grip_press` into the block's top, carry, and set it down on the target."""
    x, y, a = block.x + pick.dx, block.y + pick.dy, wrist(block.angle + pick.angle)
    tx, ty, ta = target.x + place.dx, target.y + place.dy, wrist(target.angle + place.angle)
    above = grip_height(block, cup.grip_press) + hover
    return [
        (x, y, max(carry, above), CUP_OFF, a),
        (x, y, above, CUP_OFF, a),
        (x, y, grip_height(block, cup.grip_press), CUP_GRIP, a),
        (x, y, carry, CUP_GRIP, a),
        (tx, ty, carry, CUP_GRIP, ta),
        *set_down(tx, ty, ta, target, height, place, carry, seat, cup),
    ]


def reseat(
    block: Block,
    target: Target,
    height: float,
    place: Correction,
    hover: float,
    carry: float,
    seat: float = 0.0,
    cup: Cup = DEFAULT_CUP,
) -> list[tuple]:
    """Grip a brick resting on its studs at `block`, lift it clear, move it to the target plus `place` and set it down.

    The wrist turns by the place angle without folding, so the held brick never swings half a turn."""
    tx, ty, ta = target.x + place.dx, target.y + place.dy, target.angle + place.angle
    grip = grip_height(block, cup.grip_press)
    lifted = max(grip + RESEAT_LIFT_MM, let_go_height(target, height, place.press, cup))
    return [
        (block.x, block.y, max(carry, grip + hover), CUP_OFF, block.angle),
        (block.x, block.y, grip + hover, CUP_OFF, block.angle),
        (block.x, block.y, grip, CUP_GRIP, block.angle),
        (block.x, block.y, lifted, CUP_GRIP, block.angle),
        (tx, ty, lifted, CUP_GRIP, ta),
        *set_down(tx, ty, ta, target, height, place, carry, seat, cup),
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
