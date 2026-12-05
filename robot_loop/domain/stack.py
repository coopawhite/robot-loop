"""The stacking rules: which block goes next, where it goes and how high the tower stands under it."""

import math
from dataclasses import dataclass, replace

from robot_loop.domain.judge import SEATED_MM
from robot_loop.domain.model import Block, BlockKind, Episode, Target

ON_SPOT_MM = 32.0  # half a brick's short side
CLEAR_MM = 80.0  # a free spot this far from every block has room for a brick
ORDER = ("khaki_tall_2x4", "khaki_tall_2x4", "yellow_2x4", "yellow_2x4")


@dataclass(frozen=True)
class Step:
    block: Block  # the block to pick, as the cameras see it
    target: Target
    level: int


def kind_of(name: str) -> str:
    """The kind of a block named in blocks.json: khaki_tall_2x4_1 is a khaki_tall_2x4."""
    return name.rsplit("_", 1)[0]


def body_height(kind: str, kinds: dict[str, BlockKind]) -> float:
    for k in kinds.values():
        if kind_of(k.name) == kind:
            return k.height
    raise KeyError(f"no block of kind {kind!r} in blocks.json")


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
    """The next block to put on the stack, aimed at the top of the tower as seen, or None when every block is placed, the next one isn't seen or the tower isn't as placed."""
    if len(placed) >= len(order) or not tower_stands(seen, placed, spot, kinds):
        return None
    loose = [
        b for b in seen if b.kind == order[len(placed)] and math.dist((b.x, b.y), (spot.x, spot.y)) > ON_SPOT_MM
    ]
    if not loose:
        return None
    block = min(loose, key=lambda b: math.dist((b.x, b.y), (spot.x, spot.y)))
    under = on_spot(seen, spot)
    x, y = (under[0].x, under[0].y) if under else (spot.x, spot.y)
    return Step(block, replace(spot, x=x, y=y, surface=surface(placed, kinds)), len(placed))


def remember(cell: tuple[Block, ...], seen: list[Block], spot: Target) -> tuple[Block, ...]:
    """The loose blocks off the stack spot: every one seen, and each remembered one that no seen block stands on."""
    loose = [b for b in seen if math.dist((b.x, b.y), (spot.x, spot.y)) > ON_SPOT_MM]
    kept = [c for c in cell if all(math.dist((c.x, c.y), (b.x, b.y)) > ON_SPOT_MM for b in loose)]
    return (*loose, *kept)


def forget(cell: tuple[Block, ...], picked: Block) -> tuple[Block, ...]:
    """The remembered loose blocks without the one a step picked."""
    return tuple(c for c in cell if c.kind != picked.kind or math.dist((c.x, c.y), (picked.x, picked.y)) > ON_SPOT_MM)


def above_tower(seen: list[Block], placed: tuple[str, ...], spot: Target, kinds: dict[str, BlockKind]) -> str:
    """What the cameras see on the stack spot higher than the tower in `placed`, or ''."""
    over = [b for b in on_spot(seen, spot) if b.top > surface(placed, kinds) + SEATED_MM]
    return ", ".join(f"{b.kind} with its top at {b.top:.0f} mm" for b in over)


def remembered_step(
    cell: tuple[Block, ...], placed: tuple[str, ...], order: tuple[str, ...], spot: Target, kinds: dict[str, BlockKind]
) -> Step | None:
    """The next block to stack from the remembered cell, aimed at the stack spot on the tower in `placed`, or None."""
    if len(placed) >= len(order):
        return None
    loose = [b for b in cell if b.kind == order[len(placed)]]
    if not loose:
        return None
    block = min(loose, key=lambda b: math.dist((b.x, b.y), (spot.x, spot.y)))
    return Step(block, replace(spot, surface=surface(placed, kinds)), len(placed))


def next_unstack(seen: list[Block], placed: tuple[str, ...], spot: Target, free: tuple[Target, ...]) -> Step | None:
    """The top block of the stack and a free spot for it, or None when no block is stacked or none can move."""
    tops = [b for b in on_spot(seen, spot) if placed and b.kind == placed[-1]]
    spots = [t for t in free if all(math.dist((b.x, b.y), (t.x, t.y)) >= CLEAR_MM for b in seen)]
    if not tops or not spots:
        return None
    return Step(max(tops, key=lambda b: b.top), replace(spots[0], surface=0.0), len(placed) - 1)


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
    park: tuple[float, float, float] | None = None  # x, y and cup height clear of every camera
    sheet: tuple[tuple[float, float], ...] = ()  # the A3 sheet's corners in WORLD, corner by corner


def towers(episodes: list[Episode], levels: int) -> tuple[int, int]:
    """The stack runs whose top level was placed, and the stack runs."""
    steps = [ep for ep in episodes if ep.task == "stack" and ep.stack_id]
    runs = {ep.stack_id for ep in steps}
    built = {ep.stack_id for ep in steps if ep.level == levels - 1 and ep.reward}
    return len(built), len(runs)


def stack_rate(episodes: list[Episode], levels: int) -> float:
    """The share of stack runs whose top level was placed."""
    built, runs = towers(episodes, levels)
    return built / runs if runs else 0.0


def stack_steps(episodes: list[Episode]) -> dict[tuple[str, int], list[Episode]]:
    """The stack steps that belong to a stack run, by source and policy version."""
    out: dict[tuple[str, int], list[Episode]] = {}
    for ep in episodes:
        if ep.task == "stack" and ep.stack_id:
            out.setdefault((ep.source, ep.policy_version), []).append(ep)
    return out


def rates_by_version(episodes: list[Episode], levels: int) -> dict[str, list[tuple[int, int, int]]]:
    """Per source, each policy version with its towers built and stack runs, oldest version first."""
    out: dict[str, list[tuple[int, int, int]]] = {}
    for (source, version), steps in sorted(stack_steps(episodes).items()):
        out.setdefault(source, []).append((version, *towers(steps, levels)))
    return out


def level_success(steps: list[Episode]) -> dict[int, tuple[int, int]]:
    """Per level, the steps placed and the steps tried."""
    out: dict[int, tuple[int, int]] = {}
    for ep in steps:
        placed, tried = out.get(ep.level, (0, 0))
        out[ep.level] = (placed + ep.reward, tried + 1)
    return dict(sorted(out.items()))


def newest_versions(keys, n: int = 2) -> list[tuple[str, int]]:
    """The newest `n` policy versions of each source among (source, version) keys, by source then version."""
    out = []
    for source in sorted({s for s, _ in keys}):
        out += [(source, v) for v in sorted(v for s, v in keys if s == source)[-n:]]
    return out
