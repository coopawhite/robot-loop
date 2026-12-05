"""Shared data for buildloop: what the robot was asked, what it plans, what the cameras saw, what happened.
Every agent builds against these; only the orchestrator changes them (add optional fields, never rename)."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Protocol, Tuple

# ----------------------------------------------------------------------------- the request
SHAPES = ("tower", "wall", "arch", "house", "row", "rotate", "move", "unstack", "figure", "custom")


@dataclass(frozen=True)
class Goal:
    """What was asked, in structured form. goal.parse(text) makes one; structures.design(goal, ...) uses it."""
    shape: str                              # one of SHAPES
    length: int = 1                         # bricks along the wall / row (wall, row)
    height: int = 1                         # courses (tower, wall, arch pillars)
    colours: Tuple[str, ...] = ()           # preferred colours in order, e.g. ("khaki", "yellow"); () = any
    kinds: Tuple[str, ...] = ()             # preferred kinds, e.g. ("D7", "D2"); () = any that fits
    origin: str = "centre"                  # "centre" (PR[21]), "baseplate", "here x,y" or "sheet u,v"
    yaw: float = 0.0                        # build frame angle, robot degrees
    on_existing: bool = False               # "add an arch" = build on what is already there
    bond: str = "running"                   # wall bond: "running" | "stack"
    text: str = ""                          # the words that were said or typed
    extras: Dict[str, object] = field(default_factory=dict)


# ----------------------------------------------------------------------------- the design
@dataclass(frozen=True)
class Placement:
    """One brick of a design, in the build frame (u along the build yaw, v across it, mm)."""
    index: int
    kind: str                               # bricks.json kind: "D2", "D7", "D7_end", "D3", ...
    colour: Optional[str]                   # None = any colour of that kind
    u: float
    v: float
    yaw: float                              # relative to the build yaw: 0 / 90 / 180
    level: int                              # 0 = on the sheet / baseplate
    base: float                             # mm above the sheet that its bottom rests on
    supports: Tuple[int, ...] = ()          # placement indices it sits on (empty = sheet / baseplate)
    note: str = ""


@dataclass(frozen=True)
class Blueprint:
    name: str
    goal: Goal
    origin: Tuple[float, float, float]      # robot x, y, yaw of the build frame
    placements: Tuple[Placement, ...]
    surface: str = "sheet"                  # "sheet" | "baseplate"
    needs: Dict[str, int] = field(default_factory=dict)   # e.g. {"yellow D2": 2, "khaki D7": 2}
    problems: Tuple[str, ...] = ()          # why it can't be built as asked (empty = buildable)
    notes: Tuple[str, ...] = ()


# ----------------------------------------------------------------------------- what the cameras see
@dataclass(frozen=True)
class SeenBrick:
    id: str                                 # find's id, e.g. "tan_D2_1"
    kind: str
    colour: str
    x: float                                # robot mm (brick centre)
    y: float
    yaw: float                              # robot degrees, wrapped to the kind's symmetry
    top: float                              # mm above PR[21]
    conf: float = 1.0
    cams: int = 2
    disagree_mm: float = 0.0
    flags: Tuple[str, ...] = ()


@dataclass(frozen=True)
class Grid:
    """A stud grid: the baseplate's, or a virtual one on the sheet."""
    x: float                                # robot mm of a stud-grid origin
    y: float
    yaw: float                              # robot degrees of grid +u
    pitch: float = 32.0
    surface: float = 0.0                    # mm above the sheet of the grid's top (baseplate top = 9.6)
    source: str = "sheet"                   # "baseplate" | "sheet"
    conf: float = 1.0
    extent: Tuple[float, float, float, float] = (-1e9, 1e9, -1e9, 1e9)   # u_min, u_max, v_min, v_max


@dataclass(frozen=True)
class Scene:
    bricks: Tuple[SeenBrick, ...]
    grid: Optional[Grid] = None
    t: float = 0.0                          # time.time() of the look
    health: Dict[str, object] = field(default_factory=dict)   # markers seen, reprojection, camera moved, ...
    images: Tuple[str, ...] = ()            # annotated pictures written for the log
    warnings: Tuple[str, ...] = ()


@dataclass(frozen=True)
class Grip:
    """Where the cup goes on a brick, in the brick's own frame (mm from its top-face centre)."""
    du: float = 0.0
    dv: float = 0.0
    wrist: float = 0.0                      # suggested R[15] at the pick
    score: float = 1.0                      # 0..1, how good the seal should be
    reason: str = "flat middle of the top"


# ----------------------------------------------------------------------------- what happened
OUTCOMES = ("placed", "misplaced", "not_seated", "not_lifted", "dropped", "knocked", "refused", "move_failed",
            "not_seen")


@dataclass(frozen=True)
class StepResult:
    placement: int                          # Placement.index
    brick_id: str
    outcome: str                            # one of OUTCOMES
    err_xy: Optional[float] = None          # mm, where it landed vs where it should be
    err_yaw: Optional[float] = None         # degrees
    err_top: Optional[float] = None         # mm, + = too high (on its studs)
    dx: Optional[float] = None              # robot mm of the error (seen - wanted)
    dy: Optional[float] = None
    attempt: int = 1
    plan_path: str = ""
    log_path: str = ""
    secs: float = 0.0
    note: str = ""


@dataclass(frozen=True)
class ExecResult:
    ok: bool
    exit_code: int = 0
    reason: str = ""
    plan_path: str = ""
    log_path: str = ""
    secs: float = 0.0


# ----------------------------------------------------------------------------- the two things a loop needs
class Eyes(Protocol):
    def look(self, why: str = "") -> Scene: ...


class Hands(Protocol):
    def execute(self, plan: dict, label: str) -> ExecResult: ...     # dry run, then (real only) the real run
    def park(self) -> ExecResult: ...                                # cup clear of the cameras
