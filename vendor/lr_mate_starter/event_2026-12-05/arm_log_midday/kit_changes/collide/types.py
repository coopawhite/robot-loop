"""Shared data types for the camera collision guard (collide/).  FROZEN CONTRACT: see collide/SPEC.md.

Frames and units (everything in collide/ uses these):
  * X, Y: the robot's WORLD/base frame in mm, exactly what TOUCH2 takes in R[11], R[12].
  * h:    mm above the sheet surface (the A3 marker sheet on the trolley plate).  h is exactly TOUCH2's R[13]
          for the CUP TIP, because PR[21] was taught with the cup tip touching the sheet.
          In WORLD Z the sheet surface is SHEET_Z_WORLD (cup-tip frame); the flange is TOOL_LEN above the tip.
  * angle: TOUCH2's R[15] in degrees (wrist turn about the vertical, added to PR[21]'s R = PR21_R_DEG).
  * A "cup pose" is [x, y, h, angle].
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

SHEET_Z_WORLD = -325.0      # WORLD Z of the sheet surface (mm), cup-tip frame (config pr21_mm.z)
TOOL_LEN = 250.283          # flange face to cup lip (mm), measured 5 Dec
PR21_R_DEG = 39.125         # PR[21]'s R: tool yaw at angle 0
PR21_WPR = (-180.0, 0.0, PR21_R_DEG)


@dataclass
class Capsule:
    """A swept sphere: segment p0-p1 with radius r, WORLD mm (Z is WORLD Z, not h)."""
    p0: np.ndarray
    p1: np.ndarray
    r: float
    name: str = ""


@dataclass
class Obstacle:
    """A vertical prism standing on (or above) the sheet plane.
    shape "box": size = (sx, sy) rotated by yaw_deg about the vertical; shape "cyl": size = (diameter, diameter).
    It occupies h0..h1 (mm above the sheet; h0 < 0 is allowed for things lower than the sheet)."""
    kind: str                       # "cube" | "tower" | "pole" | "camera" | "unknown" | "cart" | "base" | "handle" | ...
    x: float
    y: float
    size: Tuple[float, float]
    h0: float
    h1: float
    yaw_deg: float = 0.0
    shape: str = "box"
    label: str = ""
    source: str = ""                # "find" | "carve" | "static" | "wrist" | ...
    confidence: float = 1.0


@dataclass
class HeightMap:
    """Occupied height above the sheet on an XY grid (robot frame).  h[iy, ix] is the top of whatever stands in
    the cell whose centre is (x0 + ix * cell, y0 + iy * cell); 0 = bare table.  seen[iy, ix] is False where no
    camera could judge the cell (hidden by the arm, outside the views): treat by policy, not as free."""
    x0: float
    y0: float
    cell: float
    h: np.ndarray
    seen: np.ndarray
    stamp: float = 0.0

    def index(self, x: float, y: float) -> Tuple[int, int]:
        return int(round((x - self.x0) / self.cell)), int(round((y - self.y0) / self.cell))

    def inside(self, x: float, y: float) -> bool:
        ix, iy = self.index(x, y)
        return 0 <= ix < self.h.shape[1] and 0 <= iy < self.h.shape[0]

    def height_at(self, x: float, y: float, default: float = 0.0) -> float:
        ix, iy = self.index(x, y)
        if 0 <= ix < self.h.shape[1] and 0 <= iy < self.h.shape[0]:
            return float(self.h[iy, ix])
        return default

    def max_in_disc(self, x: float, y: float, r: float, default: float = 0.0) -> float:
        n = int(np.ceil(r / self.cell))
        ix, iy = self.index(x, y)
        best = default
        for j in range(iy - n, iy + n + 1):
            for i in range(ix - n, ix + n + 1):
                if 0 <= i < self.h.shape[1] and 0 <= j < self.h.shape[0]:
                    cx, cy = self.x0 + i * self.cell, self.y0 + j * self.cell
                    if (cx - x) ** 2 + (cy - y) ** 2 <= (r + 0.71 * self.cell) ** 2:
                        best = max(best, float(self.h[j, i]))
        return best


@dataclass
class World:
    """Everything the arm could hit, as seen now."""
    obstacles: List[Obstacle] = field(default_factory=list)
    heightmap: Optional[HeightMap] = None
    stamp: float = 0.0
    notes: List[str] = field(default_factory=list)


@dataclass
class Hit:
    part: str                       # which piece of the robot / tool / held cube
    obstacle: str                   # label or kind of what it meets
    at: Tuple[float, float, float]  # (x, y, h) where
    clearance_mm: float             # negative = overlap
    s: float = 0.0                  # 0..1 along the move


@dataclass
class MoveCheck:
    ok: bool
    min_clearance_mm: float
    problems: List[str] = field(default_factory=list)   # plain words, one per refused thing
    warnings: List[str] = field(default_factory=list)
    hits: List[Hit] = field(default_factory=list)

    def as_dict(self) -> dict:
        return {"ok": self.ok, "min_clearance_mm": round(float(self.min_clearance_mm), 1), "problems": self.problems,
                "warnings": self.warnings,
                "hits": [{"part": h.part, "obstacle": h.obstacle, "at": [round(v, 1) for v in h.at],
                          "clearance_mm": round(h.clearance_mm, 1), "s": round(h.s, 3)} for h in self.hits]}


@dataclass
class Event:
    """Something a live watcher saw while the arm was moving or about to move."""
    kind: str                       # "intruder" | "blocked_below" | "scene_changed" | "camera_lost" | "stale_frames" | ...
    cam: str                        # "A" | "B" | "wrist"
    severity: str                   # "stop" | "warn"
    text: str
    t: float = 0.0
    data: Dict = field(default_factory=dict)
