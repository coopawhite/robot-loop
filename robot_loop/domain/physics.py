"""The sim's physics: drawn from a seed within the measured and uncertain ranges, or nominal as the CAD builds it."""

import random
from dataclasses import dataclass, replace

from robot_loop.domain.model import BlockKind

MODES = ("random", "nominal")  # the first is the scenarios' default
PLA_FRICTION = (0.45, 0.35)  # static and dynamic, PLA on PLA, in cad/parts.json
MASS_SCALE = (0.85, 1.15)  # cad/parts.json expects its print masses within 15%
FRICTION_SCALE = (0.8, 1.2)
CUP_ROOM_SCALE = (0.8, 1.0)
MIN_PRESS_MM = (0.0, 6.0)  # the #142 replay's cup needs a 6 mm press; the planner presses 5 mm


@dataclass(frozen=True)
class Physics:
    seed: int
    mass_g: dict[str, float]  # per brick name in blocks.json
    static_friction: float
    dynamic_friction: float
    cup_room_along_mm: dict[str, float]
    cup_room_across_mm: dict[str, float]


def draw(mode: str, seed: int, kinds: dict[str, BlockKind]) -> Physics | None:
    """None for nominal; otherwise each brick's mass and cup room and the batch's friction, the same for a seed."""
    if mode not in MODES:
        raise ValueError(f"physics must be one of {MODES}, not {mode!r}")
    if mode == "nominal":
        return None
    rng = random.Random(f"physics-{seed}")
    names = sorted(kinds)
    static = round(PLA_FRICTION[0] * rng.uniform(*FRICTION_SCALE), 4)
    dynamic = round(PLA_FRICTION[1] * rng.uniform(*FRICTION_SCALE), 4)
    return Physics(
        seed=seed,
        mass_g={n: round(kinds[n].mass * rng.uniform(*MASS_SCALE), 2) for n in names},
        static_friction=static,
        dynamic_friction=min(dynamic, static),
        cup_room_along_mm={n: round(kinds[n].cup_room_along * rng.uniform(*CUP_ROOM_SCALE), 2) for n in names},
        cup_room_across_mm={n: round(kinds[n].cup_room_across * rng.uniform(*CUP_ROOM_SCALE), 2) for n in names},
    )


def min_press(physics: Physics, pick: int) -> float:
    """The cup's minimum press for the batch's pick-th grip, the same for a seed and pick."""
    return round(random.Random(f"press-{physics.seed}-{pick}").uniform(*MIN_PRESS_MM), 2)


def with_physics(kinds: dict[str, BlockKind], physics: Physics | None, press: float = 0.0) -> dict[str, BlockKind]:
    """The kinds with the drawn mass and cup room and this grip's minimum press, or the kinds themselves for nominal."""
    if physics is None:
        return kinds
    return {
        n: replace(
            k,
            mass=physics.mass_g[n],
            cup_room_along=physics.cup_room_along_mm[n],
            cup_room_across=physics.cup_room_across_mm[n],
            min_press=press,
        )
        for n, k in kinds.items()
    }
