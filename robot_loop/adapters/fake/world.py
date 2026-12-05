"""A pretend table of the challenge blocks with a suction rule, stacking, and a camera that is off by a hidden amount."""

import math
import random
from collections.abc import Callable
from dataclasses import dataclass, field, replace

from robot_loop.adapters import block_file
from robot_loop.domain.model import Block, BlockKind, Target
from robot_loop.domain.moves import CUP_GRIP, CUP_LET_GO, CUP_OFF
from robot_loop.domain.stack import kind_of

PLUNGER_MM = 35.0
COVER_MM = 32.0  # a block this close under another one carries it and is hidden by it
CENTRE = (-205.0, 310.0)  # the middle of where random_block puts blocks
# The arm's camera on 5 Dec: about 10 mm of fixed tool offset and about 4 mm that varies with position
# (vendor/lr_mate_starter/event_2026-12-05/cell/noise_model.json, servo.marker_to_cup_bias).
MEASURED_BIAS = (-8.0, -6.0)
MEASURED_SLOPE = ((0.02, 0.02), (-0.015, 0.025))


def by_kind(kinds: dict[str, BlockKind]) -> dict[str, BlockKind]:
    return {kind_of(k.name): k for k in kinds.values()}


@dataclass
class World:
    blocks: list[Block]
    kinds: dict[str, BlockKind] = field(default_factory=lambda: by_kind(block_file.load()))
    bias: tuple[float, float] = (6.0, -3.0)
    slope: tuple[tuple[float, float], tuple[float, float]] = ((0.0, 0.0), (0.0, 0.0))  # x and y error per mm from CENTRE
    noise_mm: float = 0.5
    held: int | None = None
    grab: tuple[float, float] = (0.0, 0.0)
    rng: random.Random = field(default_factory=lambda: random.Random(0))
    eyes: Callable[[list[Block]], list[Block]] | None = None  # renders the table and runs vision on it

    def covered(self, i: int) -> bool:
        b = self.blocks[i]
        return any(
            j not in (i, self.held) and o.top > b.top and math.dist((o.x, o.y), (b.x, b.y)) <= COVER_MM
            for j, o in enumerate(self.blocks)
        )

    def visible(self) -> list[int]:
        return [i for i in range(len(self.blocks)) if i != self.held and not self.covered(i)]

    def error(self, b: Block) -> tuple[float, float]:
        x, y = b.x - CENTRE[0], b.y - CENTRE[1]
        (xx, xy), (yx, yy) = self.slope
        return self.bias[0] + xx * x + xy * y, self.bias[1] + yx * x + yy * y

    def seen(self) -> list[Block]:
        if self.eyes is not None:
            return self.eyes([b for i, b in enumerate(self.blocks) if i != self.held])
        return [
            replace(
                b,
                x=b.x + self.error(b)[0] + self.rng.gauss(0, self.noise_mm),
                y=b.y + self.error(b)[1] + self.rng.gauss(0, self.noise_mm),
            )
            for b in (self.blocks[i] for i in self.visible())
        ]

    def resting_surface(self, x: float, y: float) -> float:
        return max(
            [b.top for i, b in enumerate(self.blocks) if i != self.held and math.dist((x, y), (b.x, b.y)) <= COVER_MM],
            default=0.0,
        )

    def arrived(self, x: float, y: float, height: float, cup: int, fault=None) -> None:
        if self.held is not None:
            b = replace(self.blocks[self.held], x=x + self.grab[0], y=y + self.grab[1])
            previous = self.blocks[self.held]
            dropped = cup == CUP_GRIP and fault and math.dist((previous.x, previous.y), (b.x, b.y)) > 0 and fault.inject("carry_drop")
            if dropped:
                b = replace(b, x=(previous.x + b.x) / 2, y=(previous.y + b.y) / 2)
            released = dropped or cup in (CUP_LET_GO, CUP_OFF)
            if released:
                b = replace(b, top=self.resting_surface(b.x, b.y) + self.kinds[b.kind].height)
            self.blocks[self.held] = b
            if released:
                self.held = None
            return
        if cup != CUP_GRIP:
            return
        for i in self.visible():
            b = self.blocks[i]
            if math.dist((x, y), (b.x, b.y)) <= self.kinds[b.kind].cup_room and b.top - PLUNGER_MM <= height <= b.top + 2:
                offset = (b.x - x, b.y - y)
                if fault and fault.inject("seal_leak", min(1.0, math.hypot(*offset) / self.kinds[b.kind].cup_room)):
                    return
                self.held, self.grab = i, offset
                return

    def scatter(self, spots: tuple[Target, ...], rng: random.Random) -> None:
        """Stands one block of each name in blocks.json on its own spot, in a random order."""
        names = sorted(k.name for k in block_file.load().values())
        chosen = rng.sample(list(spots), len(names))
        self.blocks = [
            Block(self.kinds[kind_of(n)].colour, kind_of(n), s.x, s.y, s.angle, self.kinds[kind_of(n)].height)
            for n, s in zip(names, chosen)
        ]
        self.held = None


def random_block(rng: random.Random, kinds: dict[str, BlockKind]) -> Block:
    kind = rng.choice(sorted(kinds))
    return Block(kinds[kind].colour, kind, rng.uniform(-330, -80), rng.uniform(220, 400), 0.0, kinds[kind].height)
