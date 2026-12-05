"""One stack step as a contextual bandit: what the policy sees, how its action becomes corrections, and the reward.

Actions are seven numbers scaled to about one: pick dx, dy and angle, then place dx, dy, angle and press, in the brick's frame.
"""

import math

from robot_loop.domain.judge import PLACED_MM, SEATED_MM
from robot_loop.domain.model import Block, Correction, Target
from robot_loop.domain.stack import ON_SPOT_MM

KINDS = ("khaki_tall_2x4", "off_white_2x4")
LEVELS = 4
CENTRE = (-190.0, 440.0)  # middle of the sheet, WORLD mm
SPAN = (150.0, 100.0)
MM, DEG, PRESS_MM = 10.0, 5.0, 3.0
PRESS_RANGE = (-5.0, 10.0)
ACTIONS = 7
PICK_INPUTS = len(KINDS) + 4


def observe(block: Block, level: int) -> list[float]:
    """The brick's kind, where the cameras see it and its turn, then the level; a pick looks at all but the level."""
    a = math.radians(block.angle)
    return [
        *(1.0 if block.kind == k else 0.0 for k in KINDS),
        (block.x - CENTRE[0]) / SPAN[0],
        (block.y - CENTRE[1]) / SPAN[1],
        math.sin(a),
        math.cos(a),
        level / (LEVELS - 1),
    ]


def turn(dx: float, dy: float, deg: float) -> tuple[float, float]:
    """A vector in a frame turned by deg about the vertical, given in WORLD."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return dx * c - dy * s, dx * s + dy * c


def corrections(
    action: list[float], block_angle: float, target_angle: float
) -> tuple[Correction, Correction]:
    """The pick correction in the frame of the brick as seen, and the place correction in the frame of the target."""
    pdx, pdy, pa, qdx, qdy, qa, press = action
    px, py = turn(pdx * MM, pdy * MM, block_angle)
    qx, qy = turn(qdx * MM, qdy * MM, target_angle)
    return (
        Correction(px, py, pa * DEG),
        Correction(
            qx, qy, qa * DEG, min(max(press * PRESS_MM, PRESS_RANGE[0]), PRESS_RANGE[1])
        ),
    )


def carried(
    true: Block,
    lip: tuple[float, float],
    grip_angle: float,
    place: tuple[float, float],
    place_angle: float,
) -> tuple[float, float, float]:
    """Where a gripped brick's centre lands, and how far it turned, when the cup goes from lip to place."""
    spin = place_angle - grip_angle
    ox, oy = turn(true.x - lip[0], true.y - lip[1], spin)
    return place[0] + ox, place[1] + oy, spin


def nearest(seen: list[Block], kind: str, target: Target) -> Block | None:
    same = [b for b in seen if b.kind == kind]
    return (
        min(same, key=lambda b: math.dist((b.x, b.y), (target.x, target.y)))
        if same
        else None
    )


def reward(outcome: str, after: Block | None, target: Target, height: float) -> float:
    """1 for placed, plus up to 0.5 for a brick that ends on the spot near the target and near its seated height."""
    shaped = 0.0
    if (
        after is not None
        and math.dist((after.x, after.y), (target.x, target.y)) <= ON_SPOT_MM
    ):
        off = math.dist((after.x, after.y), (target.x, target.y))
        seat = abs(after.top - (target.surface + height))
        shaped = 0.25 * max(0.0, 1 - off / (2 * PLACED_MM)) + 0.25 * max(
            0.0, 1 - seat / (2 * SEATED_MM)
        )
    return (1.0 if outcome == "placed" else 0.0) + shaped
