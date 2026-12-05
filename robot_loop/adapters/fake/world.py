"""A pretend table of the challenge blocks with a suction rule, stacking, and a camera that is off by a hidden amount."""

import json
import math
import random
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from pathlib import Path

from robot_loop.adapters import block_file
from robot_loop.domain.bandit import turn
from robot_loop.domain.model import Block, BlockKind, Target
from robot_loop.domain.moves import CUP_GRIP, CUP_LET_GO, CUP_OFF, seats
from robot_loop.domain.perception import Noise
from robot_loop.domain.stack import kind_of

PLUNGER_MM = 35.0
COVER_MM = 32.0  # a block this close under another one carries it and is hidden by it
CENTRE = (-205.0, 310.0)  # the middle of where random_block puts blocks
# The arm's camera on 5 Dec: about 10 mm of fixed tool offset and about 4 mm that varies with position
# (vendor/lr_mate_starter/event_2026-12-05/cell/noise_model.json, servo.marker_to_cup_bias).
MEASURED_BIAS = (-8.0, -6.0)
MEASURED_SLOPE = ((0.02, 0.02), (-0.015, 0.025))
NOISE_MODEL = Path(__file__).resolve().parents[3] / "vendor/lr_mate_starter/event_2026-12-05/cell/noise_model.json"


def real_cup_error(rng: random.Random, path: Path = NOISE_MODEL) -> tuple[float, float]:
    """How far the real cup tip sits from where its calibrated offset says, drawn from the fit's uncertainty, in mm."""
    sigma = json.loads(path.read_text())["real_arm"]["camera_bias_sigma_mm"]
    return round(rng.gauss(0, sigma["x"]), 2), round(rng.gauss(0, sigma["y"]), 2)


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
    grab: tuple[float, float] = (0.0, 0.0)  # the held block's centre from the cup tip, in WORLD when gripped
    grab_angle: float = 0.0  # the wrist's angle when it gripped
    turns: bool = False  # a held block turns about the cup tip with the wrist, as on the real arm
    cup: tuple[float, float] = (0.0, 0.0)  # the cup tip from where the body aims it, in WORLD mm at angle 0, turning with the wrist
    rng: random.Random = field(default_factory=lambda: random.Random(0))
    eyes: Callable[[list[Block]], list[Block]] | None = None  # renders the table and runs vision on it
    vision_noise: dict[str, Noise] | None = None  # measured per kind; replaces noise_mm and can miss a block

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
        out = []
        for b in (self.blocks[i] for i in self.visible()):
            n = Noise(sigma=self.noise_mm) if self.vision_noise is None else self.vision_noise[b.kind]
            if n.miss and self.rng.random() < n.miss:
                continue
            ex, ey = self.error(b)
            out.append(
                replace(
                    b,
                    x=b.x + ex + n.bias[0] + self.rng.gauss(0, n.sigma),
                    y=b.y + ey + n.bias[1] + self.rng.gauss(0, n.sigma),
                )
            )
        return out

    def resting_surface(self, x: float, y: float) -> float:
        return max(
            [b.top for i, b in enumerate(self.blocks) if i != self.held and math.dist((x, y), (b.x, b.y)) <= COVER_MM],
            default=0.0,
        )

    def _under(self, block: Block) -> Block | None:
        """The highest other brick whose footprint this one lands on."""
        under = [
            b for i, b in enumerate(self.blocks)
            if i != self.held and math.dist((block.x, block.y), (b.x, b.y)) <= COVER_MM
        ]
        return max(under, key=lambda b: b.top) if under else None

    def rest(self, block: Block) -> Block:
        """Where a let-go brick ends: seated and centred within the stud capture, on the studs past it, or on the plate."""
        lower = self._under(block)
        height = self.kinds[block.kind].height
        if lower is None:
            return replace(block, top=height)
        if seats(math.dist((block.x, block.y), (lower.x, lower.y))):
            return replace(block, x=lower.x, y=lower.y, top=lower.top + height)
        stud = self.kinds[lower.kind].stud_height
        return replace(block, top=lower.top + stud + height)

    def arrived(self, x: float, y: float, height: float, cup: int, angle: float = 0.0) -> None:
        tip = turn(*self.cup, angle)
        x, y = x + tip[0], y + tip[1]
        if self.held is not None:
            spin = angle - self.grab_angle if self.turns else 0.0
            gx, gy = turn(*self.grab, spin)
            held = self.blocks[self.held]
            b = replace(held, x=x + gx, y=y + gy, angle=held.angle + spin)
            self.grab, self.grab_angle = (gx, gy), angle
            if cup in (CUP_LET_GO, CUP_OFF):
                b = self.rest(b)
            self.blocks[self.held] = b
            if cup in (CUP_LET_GO, CUP_OFF):
                self.held = None
            return
        if cup != CUP_GRIP:
            return
        for i in self.visible():
            b = self.blocks[i]
            if math.dist((x, y), (b.x, b.y)) <= self.kinds[b.kind].cup_room and b.top - PLUNGER_MM <= height <= b.top + 2:
                self.held, self.grab, self.grab_angle = i, (b.x - x, b.y - y), angle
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
