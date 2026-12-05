"""The self-reset between stack runs: which brick moves next, top first, and a random clear place on the sheet for it."""

import math
import random
from dataclasses import dataclass

from robot_loop.domain.cell import inside
from robot_loop.domain.judge import SEATED_MM
from robot_loop.domain.model import Block, BlockKind, Target
from robot_loop.domain.moves import wrist
from robot_loop.domain.stack import CLEAR_MM, Step, Tower, body_height, kind_of, surface

PLACE_MAX_Y_MM = 455.0  # the wrist camera reaches the orange handrail beyond flange Y 540
MOVE_MAX_Y_MM = 480.0
GAP_MM = 20.0  # the least room between the footprints of two bricks on the plate
EDGE_MM = 32.0  # a place's centre stays this far inside the sheet
TRIES = 400


@dataclass(frozen=True)
class Area:
    """Where reset places may go: the sheet's corners in WORLD, and the x and y ranges the arm may reach."""

    sheet: tuple[tuple[float, float], ...]
    x: tuple[float, float]
    y: tuple[float, float]


def footprint(kinds: dict[str, BlockKind], kind: str) -> tuple[float, float]:
    """A kind's long and short sides."""
    return next(k.footprint for k in kinds.values() if kind_of(k.name) == kind)


def apart(a: tuple, b: tuple, gap: float) -> bool:
    """Whether two footprints (x, y, angle, long, short) stay `gap` apart, by the separating axis test."""

    def axes(angle):
        r = math.radians(angle)
        return (math.cos(r), math.sin(r)), (-math.sin(r), math.cos(r))

    def reach(f, u):
        (ex, ey), (fx, fy) = axes(f[2])
        return f[3] / 2 * abs(u[0] * ex + u[1] * ey) + f[4] / 2 * abs(u[0] * fx + u[1] * fy)

    d = (b[0] - a[0], b[1] - a[1])
    return any(abs(u[0] * d[0] + u[1] * d[1]) >= reach(a, u) + reach(b, u) + gap for u in (*axes(a[2]), *axes(b[2])))


def on_something(b: Block, kinds: dict[str, BlockKind]) -> bool:
    return b.top - body_height(b.kind, kinds) > SEATED_MM


def out_of_place(seen: list[Block], tower: Tower) -> list[Block]:
    """The bricks a reset must move, highest top first: any brick on another, on or near the stack spot, or near another."""
    spot = tower.spot
    near = [
        max(a, b, key=lambda o: (o.top, o.y))
        for i, a in enumerate(seen)
        for b in seen[i + 1:]
        if math.dist((a.x, a.y), (b.x, b.y)) < CLEAR_MM
    ]
    out = [
        b for b in seen
        if b in near or on_something(b, tower.kinds) or math.dist((b.x, b.y), (spot.x, spot.y)) < CLEAR_MM
        or (tower.sheet and not inside(b.x, b.y, tower.sheet))
    ]
    return sorted(out, key=lambda b: -b.top)


def clear(x: float, y: float, angle: float, kind: str, others: list[Block], tower: Tower, area: Area) -> bool:
    """Whether a brick of `kind` at x, y and angle stands inside the area and clear of every other brick and the stack spot."""
    if not (area.x[0] <= x <= area.x[1] and area.y[0] <= y <= area.y[1]):
        return False
    corners = (
        (x - EDGE_MM, y - EDGE_MM), (x + EDGE_MM, y - EDGE_MM), (x + EDGE_MM, y + EDGE_MM), (x - EDGE_MM, y + EDGE_MM)
    )
    if area.sheet and not all(inside(cx, cy, area.sheet) for cx, cy in corners):
        return False
    me = (x, y, angle, *footprint(tower.kinds, kind))
    spot = tower.spot
    rest = [(b.x, b.y, b.angle, b.kind) for b in others] + [(spot.x, spot.y, spot.angle, tower.order[0])]
    return all(
        math.dist((x, y), (ox, oy)) >= CLEAR_MM and apart(me, (ox, oy, oa, *footprint(tower.kinds, k)), GAP_MM)
        for ox, oy, oa, k in rest
    )


def place(block: Block, others: list[Block], tower: Tower, area: Area, rng: random.Random) -> Target | None:
    """A random clear place on the plate for `block`, square or across to the robot give or take 15 degrees, or None."""
    for _ in range(TRIES):
        x, y = rng.uniform(*area.x), rng.uniform(*area.y)
        angle = wrist(rng.choice((0.0, 90.0)) + rng.uniform(-15.0, 15.0))
        if clear(x, y, angle, block.kind, others, tower, area):
            return Target(round(x, 1), round(y, 1), round(angle, 1))
    return None


def level_of(block: Block, tower: Tower) -> int:
    """How many tower bricks stand under a brick, from its top, or 0 when its top matches no tower level."""
    rest = block.top - body_height(block.kind, tower.kinds)
    return next((n for n in range(len(tower.order)) if abs(surface(tower.order[:n], tower.kinds) - rest) <= SEATED_MM), 0)


def next_move(seen: list[Block], tower: Tower, area: Area, rng: random.Random, skip: int = 0) -> Step | None:
    """The reset's next step: the `skip`-th brick out of place, highest first, to a random clear place; None when none can move."""
    todo = out_of_place(seen, tower)[skip:]
    for block in todo:
        others = [b for b in seen if b != block]
        target = place(block, others, tower, area, rng)
        if target is not None:
            return Step(block, target, level_of(block, tower))
    return None


def too_far(moves: list[tuple]) -> int:
    """The first move, counted from 1, that goes past MOVE_MAX_Y_MM, or 0."""
    return next((i + 1 for i, m in enumerate(moves) if m[1] > MOVE_MAX_Y_MM), 0)
