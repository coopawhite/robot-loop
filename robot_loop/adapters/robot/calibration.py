"""The calibration file: where the A3 sheet sits in robot WORLD, the limit box, the stack spot, the free spots and the park pose."""

import json
import math
from dataclasses import dataclass
from pathlib import Path

from robot_loop.domain.model import Target
from robot_loop.domain.moves import DEFAULT_CUP, Cup


@dataclass(frozen=True)
class Limits:
    x: tuple[float, float]
    y: tuple[float, float]
    height: tuple[float, float]
    angle: tuple[float, float] = (-90.0, 90.0)

    def allows(self, x: float, y: float, height: float, angle: float) -> bool:
        return (
            self.x[0] <= x <= self.x[1]
            and self.y[0] <= y <= self.y[1]
            and self.height[0] <= height <= self.height[1]
            and self.angle[0] <= angle <= self.angle[1]
        )


@dataclass(frozen=True)
class Calibration:
    """The sheet's frame has its origin at the sheet's bottom-left corner, x to the right and y up, in millimetres.

    A sheet point maps to WORLD by turning rotation_deg counter-clockwise and then adding the offset; the sheet lies at WORLD z plate_z.
    """

    offset: tuple[float, float]
    rotation_deg: float
    limits: Limits
    targets: tuple[Target, ...]
    square_kind: str = "cube"
    plate_z: float = -325.0
    stack: Target | None = None
    park: tuple[float, float, float] | None = None  # x, y and cup height clear of every camera
    cup_offset: tuple[float, float] = (0.0, 0.0)  # the cup tip from the flange axis in WORLD mm at angle 0
    cup: Cup = DEFAULT_CUP  # how far the cup presses to grip, how high a held brick rides on it, and how far it pushes

    def to_world(self, x: float, y: float) -> tuple[float, float]:
        c, s = (
            math.cos(math.radians(self.rotation_deg)),
            math.sin(math.radians(self.rotation_deg)),
        )
        return (c * x - s * y + self.offset[0], s * x + c * y + self.offset[1])


def target(t: dict) -> Target:
    return Target(t["x"], t["y"], t.get("angle", 0.0))


def from_dict(d: dict) -> Calibration:
    w, lim = d["sheet_to_world"], d["limits"]
    return Calibration(
        offset=(w["x"], w["y"]),
        rotation_deg=w.get("rotation_deg", 0.0),
        limits=Limits(
            x=tuple(lim["x"]),
            y=tuple(lim["y"]),
            height=tuple(lim["height"]),
            angle=tuple(lim.get("angle", (-90.0, 90.0))),
        ),
        targets=tuple(map(target, d["targets"])),
        square_kind=d.get("square_kind", "cube"),
        plate_z=w["z"],
        stack=target(d["stack"]) if "stack" in d else None,
        park=(d["park"]["x"], d["park"]["y"], d["park"]["height"]) if "park" in d else None,
        cup_offset=(d["cup_offset_mm"]["x"], d["cup_offset_mm"]["y"]) if "cup_offset_mm" in d else (0.0, 0.0),
        cup=Cup(
            d.get("grip_press_mm", Cup.grip_press),
            d.get("cup_hold_mm", Cup.hold),
            d.get("push_mm", Cup.push),
        ),
    )


def load(path) -> Calibration:
    return from_dict(json.loads(Path(path).read_text()))
