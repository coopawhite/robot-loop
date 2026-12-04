"""The TOUCH program's contract for the simulated arm: limit box, taught point, straight-line paths and the cup rule."""

import math

import numpy as np

from robot_loop.adapters.isaac.kinematics import Arm, ik, tool_down

LIMITS = {
    "x": (-470, 140),
    "y": (120, 760),
    "h": (0, 250),
    "angle": (-90, 90),
}  # matches fake_robot.py
PR21 = {"x": -175.0, "y": 300.0, "z": -300.0}  # cup pressed on a 30 mm block, WORLD mm
PLATE_Z = -330.0
PLUNGER_MM = 35.0
LINE_STEP_MM = 2.0
MAX_JOINT_JUMP = 0.2  # rad between neighbouring path points; more means the solver changed arm configuration
BLOCKS = {  # kind: (size x, y, z in mm, cup room in mm), from the handover's block table
    "cube": ((60.0, 60.0, 60.0), 7.0),
    "brick_2x4": ((128.0, 64.0, 38.4), 10.0),
    "brick_2x3": ((96.0, 64.0, 38.4), 5.0),
    "cap_2x2": ((64.0, 64.0, 38.4), 10.0),
}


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
