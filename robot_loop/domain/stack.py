"""The stacking rules: which block goes next, where it goes and how high the tower stands under it."""

import math
from dataclasses import dataclass, replace

from robot_loop.domain.judge import SEATED_MM
from robot_loop.domain.model import Block, BlockKind, Correction, Episode, Target
from robot_loop.domain.moves import CUP_LET_GO, STUD_MM, wrist

ON_SPOT_MM = 32.0  # half a brick's short side
ON_STUDS_MM = 6.0  # a brick let go further than this from the brick below can't find the studs' holes
RESEAT_NOTE = "reseat of "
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


def clear_of(order: tuple[str, ...], kinds: dict[str, BlockKind], held: str) -> float:
    """The highest top the tower's bricks other than the held one could make, all stacked, from their CAD heights."""
    return max(0.0, surface(order, kinds) - body_height(held, kinds))


def next_step(
    seen: list[Block],
    placed: tuple[str, ...],
    order: tuple[str, ...],
    spot: Target,
    kinds: dict[str, BlockKind],
    trust: bool = False,
) -> Step | None:
    """The next block to put on the stack, aimed at the top of the tower as seen, or None when every block is placed,
    the next one isn't seen loose or the tower isn't as placed; with `trust`, `placed` is the tower whatever the cameras
    see on the stack spot."""
    if len(placed) >= len(order) or not (trust or tower_stands(seen, placed, spot, kinds)):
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


def below(seen: list[Block], step: Step, task: str, steps: list[Episode], kinds: dict[str, BlockKind]) -> Block | None:
    """The brick a stack step puts its block on, or None on the plate: where the last of `steps` that placed the level
    under it let it go, or as the cameras saw it before the step when none did."""
    if task != "stack" or not step.level:
        return None
    record = [ep for ep in steps if ep.task == "stack" and ep.level == step.level - 1 and ep.outcome == "placed"]
    if record:
        return left(record[-1], body_height(record[-1].block.kind, kinds))
    under = on_spot(seen, step.target)
    return max(under, key=lambda b: b.top) if under else None


def arrived(ep: Episode) -> bool:
    """Whether an attempt sent moves and every one of them arrived."""
    return bool(ep.moves) and all(m.get("answer") == "arrived" for m in ep.moves)


def let_go(moves: list[dict]) -> tuple[float, float, float] | None:
    """Where the cup let the block go in an attempt's moves: x, y and wrist angle, or None when it never did."""
    return next(((m["to"][0], m["to"][1], m["to"][4]) for m in moves if m["to"][3] == CUP_LET_GO), None)


def left(ep: Episode, height: float) -> Block:
    """Where a stack step left its brick: where the cup let it go, or its target, with its top seated or on the studs."""
    x, y, angle = let_go(ep.moves) or (ep.target.x, ep.target.y, ep.target.angle)
    top = ep.target.surface + height + (STUD_MM if ep.outcome == "not_seated" else 0.0)
    return Block(ep.block.colour, ep.block.kind, x, y, angle, top)


def on_studs(ep: Episode, under: Block) -> Episode:
    """A placed step whose cup let go more than ON_STUDS_MM from the brick under it, as not_seated with cause place_offset.

    The cameras report tops only at whole-brick levels and no tilt, so where the cup let go is what tells a brick left on its studs."""
    at = let_go(ep.moves)
    if ep.outcome != "placed" or at is None or math.dist(at[:2], (under.x, under.y)) <= ON_STUDS_MM:
        return ep
    return replace(ep, outcome="not_seated", cause="place_offset")


def reseat_step(ep: Episode, under: Block, height: float) -> tuple[Block, Correction]:
    """The brick where a not_seated step let it go, resting on its studs, and the place correction that sets it on `under`."""
    x, y, a = let_go(ep.moves)
    top = ep.target.surface + height + STUD_MM
    turn = wrist(under.angle - a)
    return (
        Block(ep.block.colour, ep.block.kind, x, y, a, top),
        Correction(under.x - ep.target.x, under.y - ep.target.y, a + turn - ep.target.angle, ep.place.press),
    )


def is_reseat(ep: Episode) -> bool:
    return ep.note.startswith(RESEAT_NOTE)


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


def reset_steps(episodes: list[Episode]) -> dict[tuple[str, int], int]:
    """The reset steps forever mode made, counted by source and policy version."""
    out: dict[tuple[str, int], int] = {}
    for ep in episodes:
        if ep.task == "reset":
            out[(ep.source, ep.policy_version)] = out.get((ep.source, ep.policy_version), 0) + 1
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
