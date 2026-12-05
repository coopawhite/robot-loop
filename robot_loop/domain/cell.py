"""The checks a stack or unstack run makes on the cell before its first move, each problem a plain sentence, and the
start layouts a sim run draws."""

import math
import random
from collections import Counter
from itertools import combinations

from robot_loop.domain.model import Block, Target
from robot_loop.domain.stack import CLEAR_MM, Tower, tower_stands

LAYOUTS = ("fixed", "jittered", "anywhere")
JITTER_MM = 20.0
JITTER_DEG = 30.0
GAP_MM = 10.0  # the least gap between two bricks' footprints


def inside(x: float, y: float, corners: tuple[tuple[float, float], ...]) -> bool:
    """Whether a point lies in a convex polygon given corner by corner."""
    sides = [
        (bx - ax) * (y - ay) - (by - ay) * (x - ax)
        for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1], strict=True)
    ]
    return all(s >= 0 for s in sides) or all(s <= 0 for s in sides)


def at(b: Block) -> str:
    return f"{b.kind} at ({b.x:.0f}, {b.y:.0f})"


def unsafe(seen: list[Block], tower: Tower, task: str) -> list[str]:
    """The problems an unattended run never starts with: something on the stack spot before a stack run."""
    if task != "stack":
        return []
    spot = tower.spot
    return [f"Something is on the stack spot: {at(b)}" for b in seen if math.dist((b.x, b.y), (spot.x, spot.y)) < CLEAR_MM]


def problems(seen: list[Block], tower: Tower, task: str) -> list[str]:
    """What stops the run from starting: for a stack run, every brick loose with the stack spot clear; for unstack, the full tower."""
    spot = tower.spot
    near_spot = [b for b in seen if math.dist((b.x, b.y), (spot.x, spot.y)) < CLEAR_MM]
    out = []
    if task == "stack":
        want, got = Counter(tower.order), Counter(b.kind for b in seen)
        for kind in sorted(want | got):
            if got[kind] < want[kind]:
                out.append(f"Missing: {kind} (saw {got[kind]} of {want[kind]})")
            elif got[kind] > want[kind]:
                out.append(f"Too many: {kind} (saw {got[kind]}, the tower takes {want[kind]})")
        out += unsafe(seen, tower, task)
    else:
        if not tower_stands(seen, tower.order, spot, tower.kinds):
            out.append(f"The stack spot doesn't hold the full tower of {len(tower.order)} bricks")
        out += [f"{at(b)} isn't in the tower" for b in seen if b not in near_spot]
    if tower.sheet:
        out += [f"{at(b)} is off the sheet" for b in seen if not inside(b.x, b.y, tower.sheet)]
    for a, b in combinations(seen, 2):
        gap = math.dist((a.x, a.y), (b.x, b.y))
        if gap < CLEAR_MM:
            out.append(f"{at(a)} is {gap:.0f} mm from {b.kind}; move them {CLEAR_MM:.0f} mm apart")
    return out


def footprint(x: float, y: float, angle: float, size: tuple[float, float], grow: float = 0.0):
    """The corners of a brick's base, long side at angle degrees from WORLD +x, each side moved out by grow."""
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    hl, hs = size[0] / 2 + grow, size[1] / 2 + grow
    return tuple((x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in ((hl, hs), (-hl, hs), (-hl, -hs), (hl, -hs)))


def overlap(a, b) -> bool:
    """Whether two convex polygons overlap, by the separating axis test."""
    for poly in (a, b):
        for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
            nx, ny = y2 - y1, x1 - x2
            pa, pb = [nx * x + ny * y for x, y in a], [nx * x + ny * y for x, y in b]
            if max(pa) <= min(pb) or max(pb) <= min(pa):
                return False
    return True


def _fits(brick, size, placed, areas) -> bool:
    _, x, y, angle = brick
    corners = footprint(x, y, angle, size)
    grown = footprint(x, y, angle, size, GAP_MM / 2)
    return (
        all(inside(cx, cy, area) for area in areas for cx, cy in corners)
        and all(math.dist((x, y), (p[0][1], p[0][2])) >= CLEAR_MM for p in placed)
        and not any(overlap(grown, footprint(*p[0][1:], p[1], GAP_MM / 2)) for p in placed)
    )


def layout(
    mode: str,
    sizes: dict[str, tuple[float, float]],
    spots: tuple[Target, ...],
    keep_out: Target,
    areas: tuple[tuple[tuple[float, float], ...], ...],
    rng: random.Random,
    tries: int = 200,
) -> list[tuple[str, float, float, float]]:
    """Each brick's start as (name, x, y, angle), from its footprint in sizes: on its own free spot (fixed), within
    JITTER_MM and JITTER_DEG of it (jittered), or anywhere (anywhere), every footprint inside every area, GAP_MM clear of
    the others and of a tower at keep_out, and each centre CLEAR_MM from the others'."""
    if mode not in LAYOUTS:
        raise ValueError(f"layout must be one of {LAYOUTS}, not {mode!r}")
    names = list(sizes)
    chosen = rng.sample(list(spots), len(names))
    if mode == "fixed":
        return [(n, s.x, s.y, s.angle) for n, s in zip(names, chosen)]
    xs, ys = zip(*areas[0])
    tower = (("tower", keep_out.x, keep_out.y, keep_out.angle), max(sizes.values()))
    for _ in range(tries):
        placed = [tower]
        for name, spot in zip(names, chosen):
            for _ in range(tries):
                if mode == "jittered":
                    x, y = spot.x + rng.uniform(-JITTER_MM, JITTER_MM), spot.y + rng.uniform(-JITTER_MM, JITTER_MM)
                    angle = (spot.angle + rng.uniform(-JITTER_DEG, JITTER_DEG) + 90.0) % 180.0 - 90.0
                else:
                    x, y, angle = rng.uniform(min(xs), max(xs)), rng.uniform(min(ys), max(ys)), rng.uniform(-90, 90)
                if _fits((name, x, y, angle), sizes[name], placed, areas):
                    placed.append(((name, x, y, angle), sizes[name]))
                    break
            else:
                break
        else:
            return [brick for brick, _ in placed[1:]]
    raise ValueError(f"no room for {len(names)} bricks in {tries} tries")
