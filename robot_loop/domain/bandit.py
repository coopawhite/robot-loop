"""One stack step as a contextual bandit: what the policy sees, how its action becomes corrections, and the reward.

Actions are six numbers scaled to about one: pick dx, dy and angle in the brick's frame, then place dx, dy and angle in the target's frame.
"""

import math

from robot_loop.domain.judge import PLACED_MM, SEATED_MM
from robot_loop.domain.model import Block, Correction, Target
from robot_loop.domain.stack import ON_SPOT_MM, ORDER

KINDS = tuple(sorted(set(ORDER)))
LEVELS = len(ORDER)
CENTRE = (-190.0, 440.0)  # middle of the sheet, WORLD mm
SPAN = (150.0, 100.0)
MM, DEG = 10.0, 5.0
MAX_MM, MAX_DEG = 20.0, 10.0
ACTIONS = 6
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


def bounded(dx: float, dy: float, angle: float, frame: float) -> Correction:
    """A correction given in a turned frame, at most MAX_MM long and MAX_DEG turned, or none when any part isn't finite."""
    if not all(math.isfinite(v) for v in (dx, dy, angle)):
        return Correction()
    x, y = turn(dx * MM, dy * MM, frame)
    scale = min(1.0, MAX_MM / max(math.hypot(x, y), 1e-9))
    return Correction(x * scale, y * scale, max(-MAX_DEG, min(MAX_DEG, angle * DEG)))


def corrections(action: list[float], block_angle: float, target_angle: float) -> tuple[Correction, Correction]:
    """The pick correction in the frame of the brick as seen, and the place correction in the frame of the target."""
    pdx, pdy, pa, qdx, qdy, qa = action
    return bounded(pdx, pdy, pa, block_angle), bounded(qdx, qdy, qa, target_angle)


def place_cost(action: list[float]) -> float:
    """Squared applied place displacement in units of 10 mm; pick and angle are not penalized."""
    place = bounded(*action[3:], 0.0)
    return (place.dx**2 + place.dy**2) / MM**2


def carried(
    true: Block, lip: tuple[float, float], grip_angle: float, place: tuple[float, float], place_angle: float
) -> tuple[float, float, float]:
    """Where a gripped brick's centre lands, and how far it turned, when the cup goes from lip to place."""
    spin = place_angle - grip_angle
    ox, oy = turn(true.x - lip[0], true.y - lip[1], spin)
    return place[0] + ox, place[1] + oy, spin


def placed_brick(seen: list[Block], kind: str, target: Target) -> Block | None:
    """The brick of the kind nearest the target among those seen standing on the target's surface or above it."""
    up = [b for b in seen if b.kind == kind and b.top > target.surface + SEATED_MM]
    return min(up, key=lambda b: math.dist((b.x, b.y), (target.x, target.y))) if up else None


def reward(outcome: str, after: Block | None, target: Target, height: float) -> float:
    """1 for placed, plus up to 0.5 for a brick that ends on the spot near the target and near its seated height."""
    shaped = 0.0
    if after is not None and math.dist((after.x, after.y), (target.x, target.y)) <= ON_SPOT_MM:
        off = math.dist((after.x, after.y), (target.x, target.y))
        seat = abs(after.top - (target.surface + height))
        shaped = 0.25 * max(0.0, 1 - off / (2 * PLACED_MM)) + 0.25 * max(0.0, 1 - seat / (2 * SEATED_MM))
    return (1.0 if outcome == "placed" else 0.0) + shaped
