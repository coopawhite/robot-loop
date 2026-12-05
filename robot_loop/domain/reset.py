"""The self-reset between stack runs: which brick moves next, top first, seen or only recorded, and a random clear place
on the sheet for it."""

import math
import random
from dataclasses import dataclass, replace

from robot_loop.domain.cell import inside
from robot_loop.domain.judge import SEATED_MM
from robot_loop.domain.model import Block, BlockKind, Correction, Episode, Target
from robot_loop.domain.moves import wrist
from robot_loop.domain.stack import (
    CLEAR_MM,
    Step,
    Tower,
    arrived,
    body_height,
    kind_of,
    left,
    surface,
)

PLACE_MAX_Y_MM = 540.0  # the arm reliably picks and places bricks out to Y 540
GAP_MM = 20.0  # the least room between the footprints of two bricks on the plate
EDGE_MM = 32.0  # a place's centre stays this far inside the sheet
TRIES = 400
GRID_MM = 5  # the step of the places tried when no random draw is clear
TIGHT_GAP_MM = 10.0  # the least room between footprints when the cell is too full for GAP_MM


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


def clear(
    x: float, y: float, angle: float, kind: str, others: list[Block], tower: Tower, area: Area, gap: float = GAP_MM
) -> bool:
    """Whether a brick of `kind` at x, y and angle stands inside the area and clear of every other brick and the stack
    spot, its footprint `gap` from theirs."""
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
        math.dist((x, y), (ox, oy)) >= CLEAR_MM and apart(me, (ox, oy, oa, *footprint(tower.kinds, k)), gap)
        for ox, oy, oa, k in rest
    )


def place(block: Block, others: list[Block], tower: Tower, area: Area, rng: random.Random) -> Target | None:
    """A random clear place on the plate for `block`, square or across to the robot give or take 15 degrees; when no
    draw is clear, a random one of the clear places on a GRID_MM grid with footprints TIGHT_GAP_MM apart; or None."""
    for _ in range(TRIES):
        x, y = rng.uniform(*area.x), rng.uniform(*area.y)
        angle = wrist(rng.choice((0.0, 90.0)) + rng.uniform(-15.0, 15.0))
        if clear(x, y, angle, block.kind, others, tower, area):
            return Target(round(x, 1), round(y, 1), round(angle, 1))
    xs = [c[0] for c in area.sheet] or list(area.x)
    ys = [c[1] for c in area.sheet] or list(area.y)
    x0, x1 = max(area.x[0], min(xs)), min(area.x[1], max(xs))
    y0, y1 = max(area.y[0], min(ys)), min(area.y[1], max(ys))
    grid = [
        Target(float(x), float(y), wrist(a + d))
        for x in range(math.ceil(x0), math.floor(x1) + 1, GRID_MM)
        for y in range(math.ceil(y0), math.floor(y1) + 1, GRID_MM)
        for a in (0.0, 90.0)
        for d in range(-15, 16, 5)
    ]
    fits = [t for t in grid if clear(t.x, t.y, t.angle, block.kind, others, tower, area, TIGHT_GAP_MM)]
    return rng.choice(fits) if fits else None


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



def stacked(steps: list[Episode], kinds: dict[str, BlockKind]) -> list[Step]:
    """The bricks a stack run's own record left on the stack spot, bottom up: per level, the last stack step whose moves
    all arrived, whatever the judge said, where the cup let it go, with its top seated or on the studs."""
    by_level = {}
    for ep in steps:
        if ep.task == "stack" and arrived(ep):
            by_level[ep.level] = Step(left(ep, body_height(ep.block.kind, kinds)), ep.target, ep.level)
    return [by_level[n] for n in sorted(by_level)]


def blind(step: Step, seen: list[Block], tower: Tower, area: Area, rng: random.Random) -> Step | None:
    """A move that takes a recorded tower brick from where its step let it go to a random clear place, or None."""
    target = place(step.block, seen, tower, area, rng)
    return Step(step.block, target, step.level) if target else None


def uncorrected(block: Block, pick: Correction) -> Block:
    """The block moved back by the pick correction, so the cup grips where the block was let go, not where a camera saw it."""
    return replace(block, x=block.x - pick.dx, y=block.y - pick.dy, angle=block.angle - pick.angle)
