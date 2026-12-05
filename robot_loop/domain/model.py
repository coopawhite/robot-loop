"""Blocks, targets, attempts, labels and reviews, as plain frozen data."""

from dataclasses import dataclass, field

TASKS = ("place", "stack", "unstack", "sort", "reset")
OUTCOMES = ("placed", "not_lifted", "dropped", "not_seated", "move_failed")
CAUSES = (
    "",
    "vision_miss",
    "cup_offset",
    "seal_fail",
    "drop_in_carry",
    "place_offset",
    "move_rejected",
    "out_of_reach",
    "handshake_lost",
    "timeout",
    "operator_stop",
    "unknown",
)


@dataclass(frozen=True)
class BlockKind:
    """One of the challenge blocks as its CAD model gives it, in millimetres and grams."""

    name: str
    colour: str
    footprint: tuple[float, float]  # long side, short side, at the base
    height: float  # plate to the flat top, without studs
    stud_height: float
    stud_diameter: float
    mass: float
    cup_room: float  # how far the cup lip can land from the top's centre and still lift the block
    cup_room_along: float  # the same, along the long side
    cup_room_across: float  # the same, across it
    model: str  # STEP file, from the repo root
    mesh: str  # USD file, from the repo root


@dataclass(frozen=True)
class Block:
    colour: str
    kind: str
    x: float  # mm, robot WORLD
    y: float
    angle: float  # degrees about the vertical
    top: float  # mm above the plate


@dataclass(frozen=True)
class Target:
    x: float
    y: float
    angle: float = 0.0
    surface: float = 0.0  # mm above the plate that the block's bottom rests on


@dataclass(frozen=True)
class Correction:
    dx: float = 0.0
    dy: float = 0.0
    angle: float = 0.0
    press: float = 0.0  # mm below the seated height at which the cup lets go; place corrections only


@dataclass(frozen=True)
class Episode:
    id: str
    source: str
    policy_version: int
    time: str
    block: Block
    target: Target
    correction: Correction
    outcome: str
    moves: list = field(default_factory=list)
    before_image: str = ""
    after_image: str = ""
    truth: dict | None = None
    cause: str = ""
    labelled_by: str = "judge"
    note: str = ""
    batch_id: str = ""
    ended_at: str = ""
    seen: list = field(default_factory=list)  # blocks the cameras saw after the moves, as dicts
    task: str = "place"  # place, stack, unstack, sort or reset
    level: int = 0  # blocks under the placed block, or under the picked block when unstacking
    stack_id: str = ""
    place: Correction = field(default_factory=Correction)  # the place correction for the block's kind and level
    cup: dict = field(default_factory=dict)  # the cup the moves were planned for: grip_press, hold and push in mm

    def __post_init__(self):
        if self.outcome not in OUTCOMES:
            raise ValueError(f"unknown outcome {self.outcome!r}")
        if self.cause not in CAUSES:
            raise ValueError(f"unknown cause {self.cause!r}")
        if self.task not in TASKS:
            raise ValueError(f"unknown task {self.task!r}")

    @property
    def reward(self) -> int:
        return 1 if self.outcome == "placed" else 0


@dataclass(frozen=True)
class Label:
    """One judgement of an attempt; labels are only appended, and the newest one per attempt is true."""

    episode_id: str
    outcome: str
    cause: str
    labelled_by: str
    labelled_at: str
    note: str = ""

    def __post_init__(self):
        if self.outcome not in OUTCOMES:
            raise ValueError(f"unknown outcome {self.outcome!r}")
        if self.cause not in CAUSES:
            raise ValueError(f"unknown cause {self.cause!r}")


@dataclass(frozen=True)
class Review:
    episode_id: str
    suggested_cause: str
    confidence: float = 0.0
    observations: str = ""
