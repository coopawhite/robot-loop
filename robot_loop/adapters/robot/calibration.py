"""The calibration file: where the A3 sheet sits in robot WORLD, the limit box, the stack spot, the free spots and the
tool markers on the cup's bar."""

import json
import math
from dataclasses import dataclass
from pathlib import Path

from robot_loop.domain.model import Target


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
class ToolMarkers:
    """Two ArUco DICT_4X4_50 markers lying face up on the bar that carries the cup, in millimetres.

    A marker's own frame has x from its top-left corner toward its top-right corner; the bar's frame has x from the
    first id toward the second. In both, y is x turned 90 degrees clockwise seen from above."""

    middle: dict[int, tuple[float, float]]  # the midpoint between the markers, in each marker's own frame
    size_mm: float
    cup: tuple[float, float] | None = None  # the cup's axis from the midpoint, in the bar's frame; None until measured
    above_cup_tip_mm: float | None = None  # the markers' face above the cup tip; None until measured

    @property
    def ids(self) -> tuple[int, int]:
        first, second = sorted(self.middle)
        return first, second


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
    tool: ToolMarkers | None = None

    def to_world(self, x: float, y: float) -> tuple[float, float]:
        c, s = (
            math.cos(math.radians(self.rotation_deg)),
            math.sin(math.radians(self.rotation_deg)),
        )
        return (c * x - s * y + self.offset[0], s * x + c * y + self.offset[1])


def target(t: dict) -> Target:
    return Target(t["x"], t["y"], t.get("angle", 0.0))


def tool_markers(d: dict) -> ToolMarkers:
    cup = d.get("cup_from_middle_mm")
    return ToolMarkers(
        middle={int(i): tuple(v) for i, v in d["middle_mm"].items()},
        size_mm=d["size_mm"],
        cup=None if cup is None else tuple(cup),
        above_cup_tip_mm=d.get("above_cup_tip_mm"),
    )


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
        tool=tool_markers(d["tool_markers"]) if "tool_markers" in d else None,
    )


def load(path) -> Calibration:
    return from_dict(json.loads(Path(path).read_text()))
