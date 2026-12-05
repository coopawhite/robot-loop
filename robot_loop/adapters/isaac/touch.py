"""The TOUCH program's contract for the simulated arm: limit box, taught point, straight-line paths and the cup rule."""

import math

import numpy as np

from robot_loop.adapters.isaac.kinematics import Arm, ik, tool_down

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


def grips(lip_mm, block_centre_mm, block_top_mm, room_mm, tilt_deg) -> bool:
    """The suction rule: the lip lands within the block's cup room, on its flat top, inside the plunger's travel."""
    off = math.dist(lip_mm[:2], block_centre_mm[:2])
    return (
        off <= room_mm
        and tilt_deg <= 5.0
        and block_top_mm - PLUNGER_MM <= lip_mm[2] <= block_top_mm + 2.0
    )
