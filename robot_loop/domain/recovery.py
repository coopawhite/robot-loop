"""Bounded recovery decisions shared by the stack benchmark and simulator."""

import math
from dataclasses import replace

from robot_loop.domain import stack
from robot_loop.domain.judge import SEATED_MM
from robot_loop.domain.model import Block, Correction, Episode
from robot_loop.domain.moves import CARRY_CLEAR_MM, CUP_OFF, STUD_MM, parked, wrist

MAX_RETRIES = 2
PICK_OFFSET_MM = 8.0
RESEAT_XY_MM = 3.0
RESEAT_YAW_DEG = 10.0
RESEAT_MAX_DESCENT_MM = STUD_MM + 1.5
ACTIONS = {"not_lifted": "offset_pick", "dropped": "reobserve", "not_seated": "reseat"}


def recovery_for(outcome: str, retries: int) -> str:
    return ACTIONS.get(outcome, "") if retries < MAX_RETRIES else ""


def offset_pick(block: Block, initial: Correction, retries: int) -> Correction:
    """Probe opposite sides of the original correction along the observed object axis."""
    direction = math.radians(wrist(block.angle))
    offset = PICK_OFFSET_MM if retries == 0 else -PICK_OFFSET_MM
    return replace(
        initial,
        dx=initial.dx + offset * math.cos(direction),
        dy=initial.dy + offset * math.sin(direction),
    )


def reseat_plan(
    failure: Episode,
    seen: list[Block],
    tower: stack.Tower,
) -> tuple[stack.Step, list[tuple]] | None:
    """A bounded empty-tool descent when exactly one raised, aligned object is visible."""
    target = failure.target
    tops = stack.on_spot(seen, target)
    if len(tops) != 1 or target.surface <= 0:
        return None
    block = tops[0]
    seated_top = target.surface + stack.body_height(failure.block.kind, tower.kinds)
    if (
        (block.kind, block.colour) != (failure.block.kind, failure.block.colour)
        or math.dist((block.x, block.y), (target.x, target.y)) > RESEAT_XY_MM
        or abs(wrist(block.angle - target.angle)) > RESEAT_YAW_DEG
        or not SEATED_MM < block.top - seated_top <= RESEAT_MAX_DESCENT_MM
    ):
        return None
    clear = max(b.top for b in seen) + CARRY_CLEAR_MM
    angle = wrist(block.angle)
    moves = [(block.x, block.y, z, CUP_OFF, angle) for z in (clear, seated_top, clear)]
    return stack.Step(block, target, failure.level), parked(moves, tower.park)
