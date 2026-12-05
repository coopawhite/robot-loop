"""The checks a stack or unstack run makes on the cell before its first move, each problem a plain sentence."""

import math
from collections import Counter
from itertools import combinations

from robot_loop.domain.model import Block
from robot_loop.domain.stack import CLEAR_MM, Tower, tower_stands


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
    if tower.work_area:
        out += [f"{at(b)} is outside the work area" for b in seen if not inside(b.x, b.y, tower.work_area)]
    for a, b in combinations(seen, 2):
        gap = math.dist((a.x, a.y), (b.x, b.y))
        if gap < CLEAR_MM:
            out.append(f"{at(a)} is {gap:.0f} mm from {b.kind}; move them {CLEAR_MM:.0f} mm apart")
    return out
