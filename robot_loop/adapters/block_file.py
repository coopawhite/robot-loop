"""Reads blocks.json, the one file of facts about the challenge blocks, taken from their CAD models."""

import json
from pathlib import Path

from robot_loop.domain.model import BlockKind

PATH = Path(__file__).resolve().parents[2] / "vendor/lr_mate_starter/cell_model/blocks/blocks.json"


def from_dict(d: dict) -> BlockKind:
    return BlockKind(
        name=d["name"],
        colour=d["colour"],
        footprint=tuple(d["footprint_mm"]),
        height=d["height_mm"],
        stud_height=d["stud_height_mm"],
        stud_diameter=d["stud_diameter_mm"],
        mass=d["mass_g"],
        cup_room=d["cup_room_mm"],
        cup_room_along=d.get("cup_room_along_mm", d["cup_room_mm"]),
        cup_room_across=d.get("cup_room_across_mm", d["cup_room_mm"]),
        model=d["model"],
        mesh=d["mesh"],
    )


def load(path=PATH) -> dict[str, BlockKind]:
    """Every block kind in the file, keyed by name."""
    return {k.name: k for k in map(from_dict, json.loads(Path(path).read_text())["blocks"])}
