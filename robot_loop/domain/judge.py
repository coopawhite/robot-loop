"""Decides a step's outcome from what the cameras see afterwards."""

import math

from robot_loop.domain.model import Block, Target

PLACED_MM = 20.0
MOVED_MM = 15.0
SEATED_MM = 5.0
NEAR_MISS = 0.2  # a step that passed with less than this share of its room left


def _landed(before: Block, target: Target, after: list[Block]) -> Block | None:
    same = [b for b in after if b.colour == before.colour and b.kind == before.kind]
    return (
        min(same, key=lambda b: math.dist((b.x, b.y), (target.x, target.y)))
        if same
        else None
    )


def judge(before: Block, target: Target, after: list[Block], height: float) -> str:
    """Placed when the block sits on the target with its top at the surface plus its body height."""
    block = _landed(before, target, after)
    if block is None:
        return "dropped"
    if math.dist((block.x, block.y), (target.x, target.y)) <= PLACED_MM:
        off = block.top - (target.surface + height)
        if off > SEATED_MM:
            return "not_seated"
        if off >= -SEATED_MM:
            return "placed"
    if any(
        b.colour == before.colour
        and b.kind == before.kind
        and math.dist((b.x, b.y), (before.x, before.y)) <= MOVED_MM
        for b in after
    ):
        return "not_lifted"
    return "dropped"


def pick_margin(
    lip, centre, yaw_deg: float, room_along: float, room_across: float
) -> tuple[float, float]:
    """The mm the cup lip had left before the edge of the brick's elliptical cup room, along its own direction, and that room."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    dx, dy = lip[0] - centre[0], lip[1] - centre[1]
    along, across = dx * c + dy * s, -dx * s + dy * c
    off = math.hypot(along, across)
    room = (
        off / math.hypot(along / room_along, across / room_across)
        if off
        else min(room_along, room_across)
    )
    return room - off, room


def place_margins(
    before: Block, target: Target, after: list[Block], height: float
) -> tuple[float | None, float | None]:
    """The judge's mm left to PLACED_MM from the target, and to SEATED_MM in height once on the target; None where unjudged."""
    block = _landed(before, target, after)
    if block is None:
        return None, None
    place = PLACED_MM - math.dist((block.x, block.y), (target.x, target.y))
    if place < 0:
        return place, None
    return place, SEATED_MM - abs(block.top - (target.surface + height))


def near_miss(margin: float, room: float) -> bool:
    """Whether a step passed with less than NEAR_MISS of its room left."""
    return 0 <= margin < NEAR_MISS * room


LIKELY_CAUSE = {
    "not_lifted": "seal_fail",
    "dropped": "drop_in_carry",
    "not_seated": "place_offset",
}


def suggest_cause(outcome: str, move_cause: str) -> str:
    """The cause to offer for a step's outcome: none when placed, the moves' own cause when they gave one, else the likely one."""
    if outcome == "placed":
        return ""
    return move_cause or LIKELY_CAUSE.get(outcome, "unknown")
