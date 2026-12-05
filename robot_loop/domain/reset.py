"""The self-reset between stack runs: which brick moves next, top first, seen or only recorded, and a spread layout on
the sheet for every brick it moves."""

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
GAP_MM = 20.0  # the least room a layout aims for between the footprints of two bricks on the plate
TIGHT_GAP_MM = 10.0  # the least room any place keeps between footprints
EDGE_MM = 32.0  # a place's centre stays this far inside the sheet
LAYOUTS = 16  # layouts drawn per plan; the best is kept
CANDIDATES = 24  # places drawn per brick in a layout; the one with the most room is kept
GRID_MM = 10  # the step of the places tried when no drawn place keeps TIGHT_GAP_MM


@dataclass(frozen=True)
class Area:
    """Where reset places may go: the sheet's corners in WORLD, and the x and y ranges the arm may reach."""

    sheet: tuple[tuple[float, float], ...]
    x: tuple[float, float]
    y: tuple[float, float]


def footprint(kinds: dict[str, BlockKind], kind: str) -> tuple[float, float]:
    """A kind's long and short sides."""
    return next(k.footprint for k in kinds.values() if kind_of(k.name) == kind)


def corners(f: tuple) -> list[tuple[float, float]]:
    """The corners of a footprint (x, y, angle, long, short), in turn."""
    x, y, angle, long, short = f
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    return [
        (x + c * u * long / 2 - s * v * short / 2, y + s * u * long / 2 + c * v * short / 2)
        for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))
    ]


def to_edges(p: tuple[float, float], poly: list[tuple[float, float]]) -> float:
    """The distance from a point to the nearest edge of a polygon."""
    out = math.inf
    for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1], strict=True):
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
        out = min(out, math.dist(p, (ax + t * dx, ay + t * dy)))
    return out


def gap(a: tuple, b: tuple) -> float:
    """The least distance between two footprints (x, y, angle, long, short), or minus how deep they overlap."""

    def axes(angle):
        r = math.radians(angle)
        return (math.cos(r), math.sin(r)), (-math.sin(r), math.cos(r))

    def reach(f, u):
        (ex, ey), (fx, fy) = axes(f[2])
        return f[3] / 2 * abs(u[0] * ex + u[1] * ey) + f[4] / 2 * abs(u[0] * fx + u[1] * fy)

    d = (b[0] - a[0], b[1] - a[1])
    split = max(abs(u[0] * d[0] + u[1] * d[1]) - reach(a, u) - reach(b, u) for u in (*axes(a[2]), *axes(b[2])))
    if split <= 0:
        return split
    ca, cb = corners(a), corners(b)
    return min(min(to_edges(p, cb) for p in ca), min(to_edges(p, ca) for p in cb))


def apart(a: tuple, b: tuple, room: float) -> bool:
    """Whether two footprints (x, y, angle, long, short) stay `room` apart."""
    return gap(a, b) >= room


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


def room(x: float, y: float, angle: float, kind: str, others: list[tuple], tower: Tower, area: Area) -> float | None:
    """The least gap from a brick of `kind` at x, y and angle to the footprints of `others` (x, y, angle, kind) and of a
    brick on the stack spot, or None when it stands outside the area or its centre within CLEAR_MM of theirs."""
    if not (area.x[0] <= x <= area.x[1] and area.y[0] <= y <= area.y[1]):
        return None
    square = ((x - EDGE_MM, y - EDGE_MM), (x + EDGE_MM, y - EDGE_MM), (x + EDGE_MM, y + EDGE_MM), (x - EDGE_MM, y + EDGE_MM))
    if area.sheet and not all(inside(cx, cy, area.sheet) for cx, cy in square):
        return None
    spot = tower.spot
    rest = [*others, (spot.x, spot.y, spot.angle, tower.order[0])]
    if any(math.dist((x, y), (ox, oy)) < CLEAR_MM for ox, oy, _, _ in rest):
        return None
    me = (x, y, angle, *footprint(tower.kinds, kind))
    return min(gap(me, (ox, oy, oa, *footprint(tower.kinds, k))) for ox, oy, oa, k in rest)


def where(b: Block) -> tuple:
    return (b.x, b.y, b.angle, b.kind)


def bounds(area: Area) -> tuple[tuple[float, float], tuple[float, float]]:
    """The x and y ranges where a place's centre may stand: the area, within the sheet less EDGE_MM."""
    xs = [c[0] for c in area.sheet] or [area.x[0] - EDGE_MM, area.x[1] + EDGE_MM]
    ys = [c[1] for c in area.sheet] or [area.y[0] - EDGE_MM, area.y[1] + EDGE_MM]
    x0, x1 = max(area.x[0], min(xs) + EDGE_MM), min(area.x[1], max(xs) - EDGE_MM)
    y0, y1 = max(area.y[0], min(ys) + EDGE_MM), min(area.y[1], max(ys) - EDGE_MM)
    return (x0, max(x0, x1)), (y0, max(y0, y1))


def drawn(area: Area, rng: random.Random) -> list[Target]:
    """CANDIDATES random places, square or across to the robot give or take 15 degrees."""
    (x0, x1), (y0, y1) = bounds(area)
    return [
        Target(
            round(rng.uniform(x0, x1), 1),
            round(rng.uniform(y0, y1), 1),
            round(wrist(rng.choice((0.0, 90.0)) + rng.uniform(-15.0, 15.0)), 1),
        )
        for _ in range(CANDIDATES)
    ]


def grid(area: Area) -> list[Target]:
    """Every place on a GRID_MM grid, square or across to the robot give or take 15 degrees in 5 degree steps."""
    (x0, x1), (y0, y1) = bounds(area)
    return [
        Target(float(x), float(y), wrist(a + d))
        for x in range(math.ceil(x0), math.floor(x1) + 1, GRID_MM)
        for y in range(math.ceil(y0), math.floor(y1) + 1, GRID_MM)
        for a in (0.0, 90.0)
        for d in range(-15, 16, 5)
    ]


def crossings(source: Block, target: Target, placed: list[Target]) -> int:
    """How many bricks placed earlier stand within CLEAR_MM of the line a brick is carried along."""
    dx, dy = target.x - source.x, target.y - source.y
    length = dx * dx + dy * dy or 1.0

    def off(p):
        t = max(0.0, min(1.0, ((p.x - source.x) * dx + (p.y - source.y) * dy) / length))
        return math.dist((p.x, p.y), (source.x + t * dx, source.y + t * dy))

    return sum(off(p) < CLEAR_MM for p in placed)


def lay(
    movers: list[Block], fixed: list[Block], tower: Tower, area: Area, rng: random.Random, tight: bool = False
) -> list[tuple | None]:
    """One random layout: per mover in turn, (target, room, crossings) or None, the target being of CANDIDATES random
    places clear of the fixed bricks, the places taken before it and the movers still to come, the one keeping GAP_MM,
    then carried past fewest placed bricks, then with the most room; when `tight`, the grid when none keeps TIGHT_GAP_MM."""
    out = []
    for k, block in enumerate(movers):
        before = [(t[0].x, t[0].y, t[0].angle, m.kind) if t else where(m) for m, t in zip(movers, out, strict=False)]
        others = [where(b) for b in fixed] + before + [where(b) for b in movers[k + 1:]]
        placed = [t[0] for t in out if t]

        def best(places, others=others, block=block, placed=placed):
            fits = [
                ((r >= GAP_MM, -crossings(block, t, placed), r), t)
                for t in places
                if (r := room(t.x, t.y, t.angle, block.kind, others, tower, area)) is not None and r >= TIGHT_GAP_MM
            ]
            return max(fits, default=None, key=lambda f: f[0])

        pick = best(drawn(area, rng)) or (best(grid(area)) if tight else None)
        out.append(pick and (pick[1], pick[0][2], -pick[0][1]))
    return out


def plan(movers: list[Block], fixed: list[Block], tower: Tower, area: Area, rng: random.Random) -> list[Target | None]:
    """Places for `movers`, moved in turn, among `fixed` bricks that stay: of LAYOUTS random layouts, and one more trying
    the grid when none places every brick, the one placing the most bricks, then keeping GAP_MM everywhere, then
    carrying fewest bricks past placed ones, then with the widest least gap."""

    def score(layout):
        kept = [t for t in layout if t]
        least = min((t[1] for t in kept), default=0.0)
        return len(kept), least >= GAP_MM, -sum(t[2] for t in kept), least

    best = max((lay(movers, fixed, tower, area, rng) for _ in range(LAYOUTS)), key=score)
    if None in best:
        best = max(best, lay(movers, fixed, tower, area, rng, tight=True), key=score)
    return [t and t[0] for t in best]


def level_of(block: Block, tower: Tower) -> int:
    """How many tower bricks stand under a brick, from its top, or 0 when its top matches no tower level."""
    rest = block.top - body_height(block.kind, tower.kinds)
    return next((n for n in range(len(tower.order)) if abs(surface(tower.order[:n], tower.kinds) - rest) <= SEATED_MM), 0)


def next_move(seen: list[Block], tower: Tower, area: Area, rng: random.Random, skip: int = 0) -> Step | None:
    """The reset's next step: the first brick out of place, highest first after skipping `skip`, that has a place in a
    plan for all of them among the bricks that stay; None when none can move."""
    todo = out_of_place(seen, tower)[skip:]
    fixed = [b for b in seen if b not in todo]
    for block, target in zip(todo, plan(todo, fixed, tower, area, rng), strict=True):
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


def blind(record: list[Step], seen: list[Block], tower: Tower, area: Area, rng: random.Random) -> Step | None:
    """A move that takes the top recorded tower brick from where its step let it go to its place in a plan for every
    recorded brick, top first, then every seen brick out of place away from the stack spot; or None."""
    spot = tower.spot
    loose = [b for b in out_of_place(seen, tower) if math.dist((b.x, b.y), (spot.x, spot.y)) >= CLEAR_MM]
    movers = [s.block for s in reversed(record)] + loose
    target = plan(movers, [b for b in seen if b not in loose], tower, area, rng)[0]
    return Step(record[-1].block, target, record[-1].level) if target else None


def uncorrected(block: Block, pick: Correction) -> Block:
    """The block moved back by the pick correction, so the cup grips where the block was let go, not where a camera saw it."""
    return replace(block, x=block.x - pick.dx, y=block.y - pick.dy, angle=block.angle - pick.angle)
