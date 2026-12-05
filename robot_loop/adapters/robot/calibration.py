"""The calibration file: where the A3 sheet sits in robot WORLD, the plate bricks stand on, the work area, the limit box,
the stack spot, the free spots and the park pose."""

import json
import math
from dataclasses import dataclass
from pathlib import Path

from robot_loop.domain.model import Target
from robot_loop.domain.moves import GRIP_PRESS_MM

SHEET_W_MM, SHEET_H_MM = 420.0, 297.0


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

    A sheet point maps to WORLD by turning rotation_deg counter-clockwise and then adding the offset; the sheet's top lies at
    WORLD z sheet_z, which is also PR[21]'s, and bricks stand at plate_z. work_area holds the convex polygon, corner by corner
    in WORLD, where bricks may stand; it is the sheet when the file names none.
    """

    offset: tuple[float, float]
    rotation_deg: float
    limits: Limits
    targets: tuple[Target, ...]
    square_kind: str = "cube"
    sheet_z: float = -325.0
    plate_z: float = -325.0
    work_area: tuple[tuple[float, float], ...] = ()
    stack: Target | None = None
    park: tuple[float, float, float] | None = None  # x, y and cup height clear of every camera
    cup_offset: tuple[float, float] = (0.0, 0.0)  # the cup tip from the flange axis in WORLD mm at angle 0
    grip_press: float = GRIP_PRESS_MM  # how far the cup presses into a block's top to seal on it

    def __post_init__(self):
        if not self.work_area:
            object.__setattr__(self, "work_area", sheet_corners(self))

    def to_world(self, x: float, y: float) -> tuple[float, float]:
        c, s = (
            math.cos(math.radians(self.rotation_deg)),
            math.sin(math.radians(self.rotation_deg)),
        )
        return (c * x - s * y + self.offset[0], s * x + c * y + self.offset[1])


def sheet_corners(cal: Calibration) -> tuple[tuple[float, float], ...]:
    """The sheet's corners in WORLD, corner by corner."""
    return tuple(cal.to_world(x, y) for x, y in ((0, 0), (SHEET_W_MM, 0), (SHEET_W_MM, SHEET_H_MM), (0, SHEET_H_MM)))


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
        sheet_z=w["z"],
        plate_z=d.get("plate_z", w["z"]),
        work_area=tuple((float(x), float(y)) for x, y in d.get("work_area", ())),
        stack=target(d["stack"]) if "stack" in d else None,
        park=(d["park"]["x"], d["park"]["y"], d["park"]["height"]) if "park" in d else None,
        cup_offset=(d["cup_offset_mm"]["x"], d["cup_offset_mm"]["y"]) if "cup_offset_mm" in d else (0.0, 0.0),
        grip_press=d.get("grip_press_mm", GRIP_PRESS_MM),
    )


def load(path) -> Calibration:
    return from_dict(json.loads(Path(path).read_text()))
