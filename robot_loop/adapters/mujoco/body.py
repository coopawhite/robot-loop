"""The simulated arm as a Body: the measured LR Mate cell in MuJoCo, driven as a TOUCH arm."""

import math

import numpy as np

from robot_loop.adapters.isaac.kinematics import ik, load_arm, tool_down
from robot_loop.adapters.isaac.touch import (
    PR21,
    inside_limits,
    lip_world,
    straight_line,
)
from robot_loop.adapters.mujoco.cell import DT, URDF, Cell

MOVE_MM_S = 100.0
SETTLE_STEPS = 240
SETTLE_RAD = 1e-3


def yaw_quat(deg):
    half = math.radians(deg) / 2
    return [math.cos(half), 0.0, 0.0, math.sin(half)]


def quat_yaw_tilt(q):
    """Yaw in degrees and tilt of the brick's up axis from vertical, for a wxyz quaternion."""
    w, x, y, z = q
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    up_z = 1 - 2 * (x * x + y * y)
    return yaw, math.degrees(math.acos(max(-1.0, min(1.0, up_z))))


class MuJoCoBody:
    """TOUCH moves on the MuJoCo cell. `place` and `pose` read the bricks."""

    def __init__(self, cell: Cell | None = None, speed: float = 1.0):
        self.cell = cell or Cell()
        self.arm = load_arm(URDF)
        self.speed = speed
        self.lip = np.array(lip_world(PR21["x"], PR21["y"], 100.0))
        self.angle = 0.0
        j1 = math.atan2(PR21["y"], PR21["x"])
        self.q = ik(
            self.arm,
            self.lip / 1000.0,
            tool_down(0.0),
            [j1, -0.1, -1.0, 0.0, -0.68, -j1],
        )
        self.cell.set_pose(self.q)

    def look(self):
        return []

    def move(self, x, y, height, cup, angle) -> str:
        if not inside_limits(x, y, height, angle):
            return "rejected"
        end = np.array(lip_world(x, y, height))
        path = straight_line(self.arm, self.lip, self.angle, end, angle, self.q)
        if path is None:
            return "timeout"
        self._drive(path)
        self.lip, self.angle, self.q = end, float(angle), path[-1]
        return "arrived"

    def snapshot(self) -> str:
        return ""

    def state(self) -> dict:
        x, y, z = (round(float(v), 2) for v in self.lip)
        return {
            "tool": {"x": x, "y": y, "z": z, "w": 180.0, "p": 0.0, "r": self.angle},
            "joints": {"position": [round(float(v), 5) for v in self.cell.joints()]},
            "holding": False,
        }

    def images(self) -> dict:
        return {}

    def cup_tip_mm(self) -> np.ndarray:
        return self.cell.frame_m("cup_tip") * 1000.0

    def place(self, name, x, y, bottom_z, angle) -> None:
        """Puts a brick's bottom face centre at WORLD x, y, bottom_z (mm), turned by angle."""
        self.cell.set_brick(
            name, (x / 1000.0, y / 1000.0, bottom_z / 1000.0), yaw_quat(angle)
        )

    def settle(self, steps) -> None:
        for _ in range(steps):
            self.cell.step()

    def pose(self, name):
        """A brick's bottom face centre in WORLD mm, its yaw and its tilt from upright in degrees."""
        bottom, quat = self.cell.brick_world_mm(name)
        return bottom, *quat_yaw_tilt(quat)

    def _drive(self, path):
        stride = (
            MOVE_MM_S * self.speed * DT / 2.0
        )  # path points per step; points are 2 mm apart
        k = 0.0
        while k < len(path) - 1:
            k = min(k + stride, len(path) - 1)
            self.cell.set_targets(path[round(k)])
            self.cell.step()
        target = path[-1]
        self.cell.set_targets(target)
        for _ in range(SETTLE_STEPS):
            self.cell.step()
            if np.abs(self.cell.joints() - target).max() < SETTLE_RAD:
                break
