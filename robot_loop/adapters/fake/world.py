"""A pretend table of the challenge blocks with a suction rule, stacking with studs, and a camera that is off by a hidden amount.

The camera sees the blocks and the cup's tool markers with the same hidden error, as the real cameras do.
"""

import math
import random
from dataclasses import dataclass, field, replace

from robot_loop.adapters import block_file
from robot_loop.domain.model import Block, BlockKind, Target
from robot_loop.domain.moves import CUP_GRIP, CUP_LET_GO, CUP_OFF
from robot_loop.domain.servo import Sighting
from robot_loop.domain.stack import kind_of

PLUNGER_MM = 35.0
COVER_MM = 32.0  # a block this close under another one carries it and is hidden by it
CATCH_MM = 4.75  # the tapered studs pull a brick released this close to the one under it into place


def by_kind(kinds: dict[str, BlockKind]) -> dict[str, BlockKind]:
    return {kind_of(k.name): k for k in kinds.values()}


@dataclass
class World:
    blocks: list[Block]
    kinds: dict[str, BlockKind] = field(default_factory=lambda: by_kind(block_file.load()))
    bias: tuple[float, float] = (6.0, -3.0)
    noise_mm: float = 0.5
    held: int | None = None
    grab: tuple[float, float] = (0.0, 0.0)
    rng: random.Random = field(default_factory=lambda: random.Random(0))
    tool: tuple[float, float, float] | None = None  # where the cup's axis is and its angle, after the last move
    tool_markers: bool = True

    def covered(self, i: int) -> bool:
        b = self.blocks[i]
        return any(
            j not in (i, self.held) and o.top > b.top and math.dist((o.x, o.y), (b.x, b.y)) <= COVER_MM
            for j, o in enumerate(self.blocks)
        )

    def visible(self) -> list[int]:
        return [i for i in range(len(self.blocks)) if i != self.held and not self.covered(i)]

    def seen(self) -> list[Block]:
        return [
            replace(
                b,
                x=b.x + self.bias[0] + self.rng.gauss(0, self.noise_mm),
                y=b.y + self.bias[1] + self.rng.gauss(0, self.noise_mm),
            )
            for b in (self.blocks[i] for i in self.visible())
        ]

    def cup_seen(self) -> Sighting | None:
        if self.tool is None or not self.tool_markers:
            return None
        x, y, angle = self.tool
        return Sighting(
            x + self.bias[0] + self.rng.gauss(0, self.noise_mm),
            y + self.bias[1] + self.rng.gauss(0, self.noise_mm),
            angle,
            "fake",
        )

    def under(self, x: float, y: float) -> Block | None:
        """The top block under a point, if any."""
        near = [b for i, b in enumerate(self.blocks) if i != self.held and math.dist((x, y), (b.x, b.y)) <= COVER_MM]
        return max(near, key=lambda b: b.top, default=None)

    def resting_top(self, b: Block) -> float:
        """The top of a block let go at its place: seated on the block under it, or on its studs when too far off."""
        below = self.under(b.x, b.y)
        if below is None:
            return self.kinds[b.kind].height
        studs = self.kinds[below.kind].stud_height if math.dist((b.x, b.y), (below.x, below.y)) > CATCH_MM else 0.0
        return below.top + studs + self.kinds[b.kind].height

    def arrived(self, x: float, y: float, height: float, cup: int, angle: float = 0.0) -> None:
        self.tool = (x, y, angle)
        if self.held is not None:
            b = replace(self.blocks[self.held], x=x + self.grab[0], y=y + self.grab[1])
            if cup in (CUP_LET_GO, CUP_OFF):
                b = replace(b, top=self.resting_top(b))
            self.blocks[self.held] = b
            if cup in (CUP_LET_GO, CUP_OFF):
                self.held = None
            return
        if cup != CUP_GRIP:
            return
        for i in self.visible():
            b = self.blocks[i]
            if math.dist((x, y), (b.x, b.y)) <= self.kinds[b.kind].cup_room and b.top - PLUNGER_MM <= height <= b.top + 2:
                self.held, self.grab = i, (b.x - x, b.y - y)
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
