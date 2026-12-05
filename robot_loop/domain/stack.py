"""The stacking rules: which block goes next, where it goes and how high the tower stands under it."""

import math
from dataclasses import dataclass, replace

from robot_loop.domain.judge import SEATED_MM
from robot_loop.domain.model import Block, BlockKind, Episode, Target

ON_SPOT_MM = 32.0  # half a brick's short side
CLEAR_MM = 80.0  # a free spot this far from every block has room for a brick
STUDDED_EXPLORE_MM = 2.0  # the studs catch a brick released about 4.75 mm off, less 0.88 mm per degree of twist
SQUARE_WITHIN = 0.15  # vision gives a block whose sides differ by less than this share of the long side a 90 degree period
ORDER = ("khaki_tall_2x4", "khaki_tall_2x4", "yellow_2x4", "yellow_2x4")


@dataclass(frozen=True)
class Step:
    block: Block  # the block to pick, as the cameras see it
    target: Target
    level: int


def kind_of(name: str) -> str:
    """The kind of a block named in blocks.json: khaki_tall_2x4_1 is a khaki_tall_2x4."""
    return name.rsplit("_", 1)[0]


def facts(kind: str, kinds: dict[str, BlockKind]) -> BlockKind:
    for k in kinds.values():
        if kind_of(k.name) == kind:
            return k
    raise KeyError(f"no block of kind {kind!r} in blocks.json")


def body_height(kind: str, kinds: dict[str, BlockKind]) -> float:
    return facts(kind, kinds).height


def period(kind: BlockKind) -> float:
    """The turn after which a block looks the same from above: 90 degrees for a square or round footprint, else 180."""
    long, short = kind.footprint
    return 90.0 if long - short < SQUARE_WITHIN * long else 180.0


def aim(spot: Target, surface: float, under: list[Block], kinds: dict[str, BlockKind]) -> Target:
    """The brick seen on top of the tower, turned to the equivalent of its yaw nearest the spot's angle, or the spot when none is."""
    if not under:
        return replace(spot, surface=surface)
    top, turn = under[0], period(facts(under[0].kind, kinds))
    return Target(top.x, top.y, spot.angle + (top.angle - spot.angle + turn / 2) % turn - turn / 2, surface)


def on_spot(seen: list[Block], spot: Target) -> list[Block]:
    return [b for b in seen if math.dist((b.x, b.y), (spot.x, spot.y)) <= ON_SPOT_MM]


def tower_stands(seen: list[Block], placed: tuple[str, ...], spot: Target, kinds: dict[str, BlockKind]) -> bool:
    """The cameras see the tower's top where `placed` says it is, or an empty spot when nothing is placed."""
    top = on_spot(seen, spot)
    if not placed:
        return not top
    return len(top) == 1 and top[0].kind == placed[-1] and abs(top[0].top - surface(placed, kinds)) <= SEATED_MM


def surface(placed: tuple[str, ...], kinds: dict[str, BlockKind]) -> float:
    """The height of the tower's top, where the next block's bottom rests; studs sit inside the block above."""
    return sum(body_height(kind, kinds) for kind in placed)


def next_step(
    seen: list[Block], placed: tuple[str, ...], order: tuple[str, ...], spot: Target, kinds: dict[str, BlockKind]
) -> Step | None:
    """The next block to put on the stack, or None when every block is placed, the next one isn't seen or the tower isn't as placed."""
    if len(placed) >= len(order) or not tower_stands(seen, placed, spot, kinds):
        return None
    loose = [
        b for b in seen if b.kind == order[len(placed)] and math.dist((b.x, b.y), (spot.x, spot.y)) > ON_SPOT_MM
    ]
    if not loose:
        return None
    block = min(loose, key=lambda b: math.dist((b.x, b.y), (spot.x, spot.y)))
    return Step(block, aim(spot, surface(placed, kinds), on_spot(seen, spot), kinds), len(placed))


def next_unstack(seen: list[Block], placed: tuple[str, ...], spot: Target, free: tuple[Target, ...]) -> Step | None:
    """The top block of the stack and a free spot for it, or None when no block is stacked or none can move."""
    tops = [b for b in on_spot(seen, spot) if placed and b.kind == placed[-1]]
    spots = [t for t in free if all(math.dist((b.x, b.y), (t.x, t.y)) >= CLEAR_MM for b in seen)]
    if not tops or not spots:
        return None
    return Step(max(tops, key=lambda b: b.top), replace(spots[0], surface=0.0), len(placed) - 1)


def exploration(task: str, level: int, mm: float) -> float:
    """How far a step's pick may explore: at most STUDDED_EXPLORE_MM when the block goes onto another block's studs."""
    return min(mm, STUDDED_EXPLORE_MM) if task == "stack" and level > 0 else mm


def done(task: str, placed: tuple[str, ...], order: tuple[str, ...]) -> bool:
    return placed == order if task == "stack" else not placed


def after(task: str, placed: tuple[str, ...], kind: str) -> tuple[str, ...]:
    """The tower's kinds once a step of the task has placed its block."""
    return (*placed, kind) if task == "stack" else placed[:-1]


@dataclass(frozen=True)
class Tower:
    """What a stack run builds: the kinds bottom up, where it stands, the free spots, and the block facts by name."""

    order: tuple[str, ...]
    spot: Target
    free: tuple[Target, ...]
    kinds: dict[str, BlockKind]


def stack_rate(episodes: list[Episode], levels: int) -> float:
    """The share of stack runs whose top level was placed."""
    steps = [ep for ep in episodes if ep.task == "stack" and ep.stack_id]
    runs = {ep.stack_id for ep in steps}
    built = {ep.stack_id for ep in steps if ep.level == levels - 1 and ep.reward}
    return len(built) / len(runs) if runs else 0.0
