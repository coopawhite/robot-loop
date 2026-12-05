"""The cell file: the suction tool and the fixed things around the arm, for the collision guard."""

import json
from pathlib import Path

from robot_loop.domain.collision import BAR_YAWS_UNKNOWN, Capsule, Cell

PATH = Path(__file__).resolve().parents[3] / "calibration/cell.json"


def capsule(d: dict) -> Capsule:
    return Capsule(tuple(d["from"]), tuple(d["to"]), d["r"], d["name"])


def from_dict(d: dict) -> Cell:
    """A null bar direction checks both ends of the bar."""
    yaw = d["bar_yaw_deg"]
    placeholders = [o["name"] for o in d["obstacles"] if not o.get("measured", True)]
    return Cell(
        tool=tuple(map(capsule, d["tool"])),
        obstacles=tuple(map(capsule, d["obstacles"])),
        bar_yaws=BAR_YAWS_UNKNOWN if yaw is None else (yaw,),
        tool_length=d["tool_length_mm"],
        clearance=d["clearance_mm"],
        self_clearance=d["self_clearance_mm"],
        plate_top=d["plate_top_mm"],
        unmeasured=(*placeholders, *(["tool bar direction"] if yaw is None else [])),
    )


def load(path=PATH) -> Cell:
    return from_dict(json.loads(Path(path).read_text()))
