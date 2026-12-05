"""Colour zones and the final-scene verdict for the four-brick plate sort."""

import math
from collections import Counter
from dataclasses import dataclass

from robot_loop.domain.judge import SEATED_MM
from robot_loop.domain.model import Block, BlockKind, Target


@dataclass(frozen=True)
class Zone:
    x: float
    y: float = 535.0
    width: float = 196.0
    depth: float = 242.0

    def contains(self, block: Block, kind: BlockKind) -> bool:
        angle = math.radians(block.angle)
        c, s = abs(math.cos(angle)), abs(math.sin(angle))
        length, width = kind.footprint
        return (
            2 * abs(block.x - self.x) + length * c + width * s <= self.width
            and 2 * abs(block.y - self.y) + length * s + width * c <= self.depth
        )


ZONES = {"yellow": Zone(-325), "khaki": Zone(-65)}
REQUEST = Counter({"yellow": 2, "khaki": 2})


def sort_targets(blocks: list[Block]) -> list[tuple[Block, Target]]:
    """Assign separate resting places in colour order from the initial scatter observation."""
    if Counter(b.colour for b in blocks) != REQUEST:
        raise ValueError("sorting requires two yellow and two khaki bricks")
    steps = []
    for colour, zone in ZONES.items():
        pair = sorted(
            (b for b in blocks if b.colour == colour), key=lambda b: (b.y, b.x)
        )
        for block, offset in zip(pair, (-55, 55), strict=True):
            steps.append((block, Target(zone.x, zone.y + offset)))
    return steps


def sort_verdict(blocks: list[Block], kinds: dict[str, BlockKind]) -> str:
    if Counter(b.colour for b in blocks) != REQUEST:
        return "inventory_mismatch"
    for block in blocks:
        kind = kinds.get(block.kind)
        if kind is None or kind.colour != block.colour:
            return "inventory_mismatch"
        if abs(block.top - kind.height) > SEATED_MM:
            return "not_on_plate"
        if not ZONES[block.colour].contains(block, kind):
            if any(zone.contains(block, kind) for zone in ZONES.values()):
                return "wrong_colour_zone"
            return "outside_zone"
    return "sorted"
