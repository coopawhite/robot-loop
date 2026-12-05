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
EDGE_MM = 40.0  # a 2x4 brick's half length plus a little


def inside(x: float, y: float, corners: tuple[tuple[float, float], ...]) -> bool:
    """Whether a point lies in a convex polygon given corner by corner."""
    sides = [
        (bx - ax) * (y - ay) - (by - ay) * (x - ax)
        for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1], strict=True)
    ]
    return all(s >= 0 for s in sides) or all(s <= 0 for s in sides)


def at(b: Block) -> str:
    return f"{b.kind} at ({b.x:.0f}, {b.y:.0f})"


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
        out += [f"Something is on the stack spot: {at(b)}" for b in near_spot]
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


def _fits(x, y, placed, keep_out, areas) -> bool:
    inner = [(x + dx, y + dy) for dx, dy in ((0, 0), (EDGE_MM, 0), (-EDGE_MM, 0), (0, EDGE_MM), (0, -EDGE_MM))]
    return all(inside(px, py, area) for area in areas for px, py in inner) and all(
        math.dist((x, y), p) >= CLEAR_MM for p in [keep_out, *((b[1], b[2]) for b in placed)]
    )


def layout(
    mode: str,
    names: list[str],
    spots: tuple[Target, ...],
    keep_out: tuple[float, float],
    areas: tuple[tuple[tuple[float, float], ...], ...],
    rng: random.Random,
    tries: int = 1000,
) -> list[tuple[str, float, float, float]]:
    """Each named brick's start as (name, x, y, angle): on its own free spot (fixed), within JITTER_MM and JITTER_DEG of
    it (jittered), or anywhere EDGE_MM inside every area (anywhere), each at least CLEAR_MM from the others and keep_out."""
    if mode not in LAYOUTS:
        raise ValueError(f"layout must be one of {LAYOUTS}, not {mode!r}")
    chosen = rng.sample(list(spots), len(names))
    if mode == "fixed":
        return [(n, s.x, s.y, s.angle) for n, s in zip(names, chosen)]
    xs, ys = zip(*areas[0])
    out: list[tuple[str, float, float, float]] = []
    for name, spot in zip(names, chosen):
        for _ in range(tries):
            if mode == "jittered":
                x, y = spot.x + rng.uniform(-JITTER_MM, JITTER_MM), spot.y + rng.uniform(-JITTER_MM, JITTER_MM)
                angle = (spot.angle + rng.uniform(-JITTER_DEG, JITTER_DEG) + 90.0) % 180.0 - 90.0
                if _fits(x, y, out, keep_out, ()):
                    break
            else:
                x, y, angle = rng.uniform(min(xs), max(xs)), rng.uniform(min(ys), max(ys)), rng.uniform(-90.0, 90.0)
                if _fits(x, y, out, keep_out, areas):
                    break
        else:
            raise ValueError(f"no room for {name} in {tries} tries")
        out.append((name, x, y, angle))
    return out
