"""The camera correction loop's rules: from where the cameras see the cup and where it should be, the next nudge or a stop.

Positions are robot WORLD millimetres. A nudge moves the cup in x and y only; the tool's yaw is recorded, not corrected.
"""

import math
from dataclasses import dataclass

from robot_loop.domain.moves import PICK_HOVER, PLACE_HOVER

NUDGE, DONE, BLIND, GIVE_UP = "nudge", "done", "blind", "give_up"


@dataclass(frozen=True)
class Settings:
    tolerance_mm: float = 1.5
    max_nudges: int = 3
    max_nudge_mm: float = 15.0
    max_total_mm: float = 20.0
    max_first_mm: float = 20.0


@dataclass(frozen=True)
class Sighting:
    """The cup's axis as the cameras measured it, and the tool markers' top-edge direction about the vertical."""

    x: float
    y: float
    yaw: float | None = None  # degrees in WORLD
    how: str = ""


@dataclass(frozen=True)
class Decision:
    verdict: str  # nudge, done, blind or give_up
    error: float | None = None  # mm from the cup to its aim at this look
    dx: float = 0.0
    dy: float = 0.0
    reason: str = ""


def decide(
    cup: Sighting | None,
    aim: tuple[float, float],
    nudges: list[tuple[float, float]],
    errors: list[float],
    s: Settings,
) -> Decision:
    """The next nudge at one hover, given the nudges made there so far and the error each earlier look measured."""
    if cup is None:
        return Decision(BLIND, reason="the cameras give no cup position")
    ex, ey = aim[0] - cup.x, aim[1] - cup.y
    error = math.hypot(ex, ey)
    if error <= s.tolerance_mm:
        return Decision(DONE, error)
    if not nudges and error > s.max_first_mm:
        return Decision(GIVE_UP, error, reason=f"the first error is {error:.1f} mm, over {s.max_first_mm:.0f} mm")
    if errors and error >= errors[-1]:
        return Decision(GIVE_UP, error, reason=f"not improving: {error:.1f} mm after {errors[-1]:.1f} mm")
    if len(nudges) >= s.max_nudges:
        return Decision(GIVE_UP, error, reason=f"still {error:.1f} mm after {len(nudges)} nudges")
    scale = min(1.0, s.max_nudge_mm / error)
    dx, dy = ex * scale, ey * scale
    tx, ty = total(nudges)
    if math.hypot(tx + dx, ty + dy) > s.max_total_mm:
        return Decision(GIVE_UP, error, reason=f"the nudges would add up to over {s.max_total_mm:.0f} mm")
    return Decision(NUDGE, error, dx, dy)


def stages(n_moves: int) -> dict[int, tuple[str, int]]:
    """Each hover move of a plan: its stage and the end of the moves a nudge there carries to."""
    return {PICK_HOVER: ("pick", PLACE_HOVER), PLACE_HOVER: ("place", n_moves)}


def total(nudges: list[tuple[float, float]]) -> tuple[float, float]:
    return (sum(n[0] for n in nudges), sum(n[1] for n in nudges))


def shift(moves: list[tuple], start: int, end: int, dx: float, dy: float) -> list[tuple]:
    """The plan with moves start to end - 1 moved by dx and dy, and every other move as it was."""
    return [(m[0] + dx, m[1] + dy, *m[2:]) if start <= i < end else m for i, m in enumerate(moves)]


def place_aim(target: tuple[float, float], grip: tuple[float, float] | None, turn: float = 0.0) -> tuple[float, float]:
    """Where the cup goes so the held block lands on target: `grip` is the block's offset from the cup measured at the
    pick, and `turn` is the wrist's turn since then in degrees, counter-clockwise seen from above."""
    if grip is None:
        return target
    c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
    return (target[0] - (c * grip[0] - s * grip[1]), target[1] - (s * grip[0] + c * grip[1]))
