"""A pretend table of blocks with a suction rule and a camera that is off by a hidden amount."""

import math
import random
from dataclasses import dataclass, field, replace

from robot_loop.domain.model import Block
from robot_loop.domain.moves import CUP_GRIP, CUP_LET_GO, CUP_OFF

TAUGHT_BLOCK_MM = 30.0
PLUNGER_MM = 35.0
KINDS = {  # kind: (height mm, cup room mm), from the handover's block table
    "cube": (60.0, 7.0),
    "brick_2x4": (38.4, 10.0),
    "brick_2x3": (38.4, 5.0),
    "cap_2x2": (38.4, 10.0),
}
COLOURS = ("red", "blue", "green", "orange", "purple")


@dataclass
class World:
    blocks: list[Block]
    bias: tuple[float, float] = (6.0, -3.0)
    noise_mm: float = 0.5
    held: int | None = None
    grab: tuple[float, float] = (0.0, 0.0)
    rng: random.Random = field(default_factory=lambda: random.Random(0))

    def seen(self) -> list[Block]:
        return [
            replace(
                b,
                x=b.x + self.bias[0] + self.rng.gauss(0, self.noise_mm),
                y=b.y + self.bias[1] + self.rng.gauss(0, self.noise_mm),
            )
            for i, b in enumerate(self.blocks)
            if i != self.held
        ]

    def arrived(self, x: float, y: float, height: float, cup: int) -> None:
        lip = TAUGHT_BLOCK_MM + height
        if self.held is not None:
            b = self.blocks[self.held]
            self.blocks[self.held] = replace(b, x=x + self.grab[0], y=y + self.grab[1])
            if cup in (CUP_LET_GO, CUP_OFF):
                self.held = None
            return
        if cup != CUP_GRIP:
            return
        for i, b in enumerate(self.blocks):
            room = KINDS[b.kind][1]
            if (
                math.dist((x, y), (b.x, b.y)) <= room
                and b.top - PLUNGER_MM <= lip <= b.top + 2
            ):
                self.held, self.grab = i, (b.x - x, b.y - y)
                return


def random_block(rng: random.Random, kind: str | None = None) -> Block:
    kind = kind or rng.choice(list(KINDS))
    return Block(
        colour=rng.choice(COLOURS),
        kind=kind,
        x=rng.uniform(-330, -80),
        y=rng.uniform(220, 400),
        angle=0.0,
        top=KINDS[kind][0],
    )
