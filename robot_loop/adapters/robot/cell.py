"""The cell file: the suction tool and the fixed things around the arm, with a pole and a camera from each camera file, for the collision guard."""

import json
from pathlib import Path

from robot_loop.adapters.robot import cameras as camera_files
from robot_loop.domain.collision import BAR_YAWS_UNKNOWN, Capsule, Cell, camera_mount

PATH = Path(__file__).resolve().parents[3] / "calibration/cell.json"
CAMERAS = PATH.parent / "cameras"


def capsule(d: dict) -> Capsule:
    return Capsule(tuple(d["from"]), tuple(d["to"]), d["r"], d["name"])


def from_dict(d: dict, camera_folder=CAMERAS) -> Cell:
    """A null bar direction checks both ends of the bar; each named camera's file places its pole and its body."""
    yaw, mounts = d["bar_yaw_deg"], d["camera_poles"]
    placeholders = [o["name"] for o in d["obstacles"] if not o.get("measured", True)]
    posts = [
        part
        for name in mounts["cameras"]
        for part in camera_mount(name, camera_files.load(Path(camera_folder) / f"{name}.json").pose.position, mounts["pole_r"], mounts["camera_r"])
    ]
    return Cell(
        tool=tuple(map(capsule, d["tool"])),
        obstacles=(*map(capsule, d["obstacles"]), *posts),
        bar_yaws=BAR_YAWS_UNKNOWN if yaw is None else (yaw,),
        tool_length=d["tool_length_mm"],
        clearance=d["clearance_mm"],
        self_clearance=d["self_clearance_mm"],
        plate_top=d["plate_top_mm"],
        unmeasured=(*placeholders, *(["tool bar direction"] if yaw is None else [])),
    )


def load(path=PATH, camera_folder=CAMERAS) -> Cell:
    return from_dict(json.loads(Path(path).read_text()), camera_folder)
