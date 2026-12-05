"""The TOUCH program's contract for the simulated arm: limit box, taught point, straight-line paths and the cup rule."""

import math

import numpy as np

from robot_loop.adapters.isaac.kinematics import Arm, ik, tool_down
from robot_loop.domain.model import BlockKind

LIMITS = {
    "x": (-510, 160),
    "y": (150, 745),
    "h": (0, 500),
    "angle": (-90, 90),
}  # matches fake_robot.py
PR21 = {"x": -189.485, "y": 473.568, "z": -325.0}  # cup tip on the sheet, WORLD mm
SHEET_Z = -325.0  # the top of the 5 mm sheet, WORLD mm
PLUNGER_MM = 35.0
LINE_STEP_MM = 2.0
LIP_MM = 42.0  # the cup lip's diameter
STUD_PITCH_MM = 32.0
STUD_TOP_SEALS = False  # whether the lip still seals with a stud top under it; #21's suction test will tell
CALIBRATED_MIN_PRESS_MM = 6.0  # the real cup left bricks at a 5 mm press (#83) and lifted every one at 10 mm (#37)
MAX_JOINT_JUMP = 0.2  # rad between neighbouring path points; more means the solver changed arm configuration


def inside_limits(x, y, height, angle) -> bool:
    box = {"x": x, "y": y, "h": height, "angle": angle}
    return all(lo <= box[k] <= hi for k, (lo, hi) in LIMITS.items())


def lip_world(x, y, height) -> tuple[float, float, float]:
    """The cup lip's WORLD position in mm for a TOUCH target."""
    return (x, y, PR21["z"] + height)


def straight_line(arm: Arm, start_mm, start_angle, end_mm, end_angle, seed):
    """Joint angles along a straight line of the cup lip, one point per LINE_STEP_MM, or None when any point is out of reach."""
    start, end = np.asarray(start_mm, float), np.asarray(end_mm, float)
    n = max(
        1,
        math.ceil(
            max(np.linalg.norm(end - start), abs(end_angle - start_angle))
            / LINE_STEP_MM
        ),
    )
    path, q = [], np.asarray(seed, float)
    for i in range(1, n + 1):
        f = i / n
        p = (start + (end - start) * f) / 1000.0
        nxt = ik(arm, p, tool_down(start_angle + (end_angle - start_angle) * f), q)
        if nxt is None or np.abs(nxt - q).max() > MAX_JOINT_JUMP:
            return None
        path.append(nxt)
        q = nxt
    return path


def in_cup_room(offset_mm, yaw_deg, kind: BlockKind) -> bool:
    """Whether the lip, offset from the top's centre in WORLD mm, lands within the brick's cup room along and across it."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    along, across = offset_mm[0] * c + offset_mm[1] * s, -offset_mm[0] * s + offset_mm[1] * c
    return (along / kind.cup_room_along) ** 2 + (across / kind.cup_room_across) ** 2 <= 1.0 and (
        STUD_TOP_SEALS or not stud_under_lip(along, across, kind)
    )


def stud_under_lip(along, across, kind: BlockKind) -> bool:
    """Whether the lip, at this offset in the brick's frame, rests on one of the 2xN brick's end studs."""
    ends = (kind.footprint[0] - STUD_PITCH_MM) / 2, (kind.footprint[1] - STUD_PITCH_MM) / 2
    return any(
        math.dist((along, across), (i * ends[0], j * ends[1])) < (LIP_MM + kind.stud_diameter) / 2
        for i in (-1, 1)
        for j in (-1, 1)
    )


def grips(lip_mm, block_centre_mm, yaw_deg, block_top_mm, kind: BlockKind, tilt_deg, min_press_mm=0.0) -> bool:
    """The suction rule: the lip lands within the block's cup room, on its flat top, inside the plunger's travel,
    and at least min_press_mm below the top when that is above 0."""
    offset = (lip_mm[0] - block_centre_mm[0], lip_mm[1] - block_centre_mm[1])
    highest = block_top_mm + 2.0 if min_press_mm == 0 else block_top_mm - min_press_mm
    return (
        in_cup_room(offset, yaw_deg, kind)
        and tilt_deg <= 5.0
        and block_top_mm - PLUNGER_MM <= lip_mm[2] <= highest
    )
