"""The simulated arm as a Body: the measured LR Mate cell in MuJoCo, driven as a TOUCH arm."""

import math
import random
import time
from dataclasses import asdict, dataclass, replace

import mujoco
import numpy as np

from robot_loop.adapters.isaac.body import seen_angle
from robot_loop.adapters.isaac.kinematics import ik, load_arm, tool_down
from robot_loop.adapters.isaac.touch import (
    PR21,
    SHEET_Z,
    grips,
    inside_limits,
    lip_world,
    straight_line,
)
from robot_loop.adapters.mujoco.cell import DT, URDF, Cell
from robot_loop.domain.model import Block
from robot_loop.domain.moves import CUP_GRIP
from robot_loop.domain.stack import ON_SPOT_MM, kind_of

MOVE_MM_S = 100.0
SETTLE_STEPS = 240
SETTLE_RAD = 1e-3
RELEASE_ABOVE_MM = 0.5


class ViewerClosed(Exception):
    """The MuJoCo window was closed while the arm was moving."""


@dataclass
class Held:
    name: str
    offset: np.ndarray  # brick centre minus cup lip, in WORLD mm, at the grip
    press_mm: float  # how far the brick's top sits above the lip
    angle: float
    yaw: float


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
    """TOUCH moves on the MuJoCo cell. The cup carries a brick it grips, and `look` reports the others."""

    def __init__(self, cell: Cell | None = None, speed: float = 1.0):
        self.cell = cell or Cell()
        self.arm = load_arm(URDF)
        self.speed = speed
        self.lip = np.array(lip_world(PR21["x"], PR21["y"], 100.0))
        self.angle = 0.0
        self.held: Held | None = None
        self.on_table: tuple[str, ...] = ()
        self._viewer = None
        self.camera_error = (0.0, 0.0)
        j1 = math.atan2(PR21["y"], PR21["x"])
        self.q = ik(
            self.arm,
            self.lip / 1000.0,
            tool_down(0.0),
            [j1, -0.1, -1.0, 0.0, -0.68, -j1],
        )
        self.cell.set_pose(self.q)

    def look(self) -> list[Block]:
        """Every brick on the table that no other brick hides, shifted by the hidden camera error."""
        held = self.held.name if self.held else None
        bricks = {n: self.truth_of(n) for n in self.on_table if n != held}
        ex, ey = self.camera_error
        return [
            replace(b, x=round(b.x + ex, 2), y=round(b.y + ey, 2))
            for n, b in bricks.items()
            if not any(
                o.top > b.top and math.dist((o.x, o.y), (b.x, b.y)) <= ON_SPOT_MM
                for m, o in bricks.items()
                if m != n
            )
        ]

    def move(self, x, y, height, cup, angle) -> str:
        if not inside_limits(x, y, height, angle):
            return "rejected"
        end = np.array(lip_world(x, y, height))
        path = straight_line(self.arm, self.lip, self.angle, end, angle, self.q)
        if path is None:
            return "timeout"
        self._drive(path)
        self.lip, self.angle, self.q = end, float(angle), path[-1]
        if self.held is not None and cup != CUP_GRIP:
            self._release()
        elif self.held is None and cup == CUP_GRIP:
            self._try_grip()
        return "arrived"

    def snapshot(self) -> str:
        return ""

    def state(self) -> dict:
        x, y, z = (round(float(v), 2) for v in self.lip)
        return {
            "tool": {"x": x, "y": y, "z": z, "w": 180.0, "p": 0.0, "r": self.angle},
            "joints": {"position": [round(float(v), 5) for v in self.cell.joints()]},
            "holding": self.held is not None,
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
        self.on_table = tuple(sorted({*self.on_table, name}))

    def settle(self, steps) -> None:
        for _ in range(steps):
            self._step()

    def pose(self, name):
        """A brick's bottom face centre in WORLD mm, its yaw and its tilt from upright in degrees."""
        bottom, quat = self.cell.brick_world_mm(name)
        return bottom, *quat_yaw_tilt(quat)

    def watch(self, viewer) -> None:
        """Refreshes this window on every physics step, in time with the model."""
        self._viewer = viewer
        self._shown = time.perf_counter()

    def scatter(self, spots: tuple, rng: random.Random) -> None:
        """Stands every brick on its own free spot, in a random order."""
        if self.held is not None:
            self._collide(self.held.name, True)
            self.held = None
        names = sorted(self.cell.kinds)
        chosen = rng.sample(list(spots), len(names))
        self.on_table = ()
        for name, spot in zip(names, chosen):
            self._collide(name, True)
            self.place(name, spot.x, spot.y, SHEET_Z + 1.0, spot.angle)
        self.settle(60)

    def truth(self) -> dict:
        """Every brick on the table by its name in blocks.json."""
        return {name: asdict(self.truth_of(name)) for name in self.on_table}

    def truth_of(self, name) -> Block:
        """A brick's true pose, in the same terms the cameras report."""
        kind = self.cell.kinds[name]
        bottom, yaw, tilt = self.pose(name)
        top = bottom[2] + kind.height * math.cos(math.radians(tilt)) - SHEET_Z
        return Block(
            kind.colour,
            kind_of(name),
            round(float(bottom[0]), 2),
            round(float(bottom[1]), 2),
            round(seen_angle(kind, yaw), 2),
            round(float(top), 2),
        )

    def _drive(self, path):
        stride = (
            MOVE_MM_S * self.speed * DT / 2.0
        )  # path points per step; points are 2 mm apart
        k = 0.0
        while k < len(path) - 1:
            k = min(k + stride, len(path) - 1)
            self.cell.set_targets(path[round(k)])
            self._step()
        target = path[-1]
        self.cell.set_targets(target)
        for _ in range(SETTLE_STEPS):
            self._step()
            if np.abs(self.cell.joints() - target).max() < SETTLE_RAD:
                break

    def _step(self):
        if self.held is not None:
            self._carry()
        self.cell.step()
        viewer = self._viewer
        if viewer is None:
            return
        if not viewer.is_running():
            raise ViewerClosed
        viewer.sync()
        remaining = self.cell.model.opt.timestep - (time.perf_counter() - self._shown)
        if remaining > 0:
            time.sleep(remaining)
        self._shown = time.perf_counter()

    def _tool(self):
        """The cup lip in WORLD mm and the tool angle in degrees, from the arm's joints."""
        pose = self.arm.fk(self.cell.joints())
        return pose[:3, 3] * 1000.0, math.degrees(math.atan2(pose[1, 0], pose[0, 0]))

    def _carry(self):
        held = self.held
        lip, angle = self._tool()
        turn = math.radians(angle - held.angle)
        c, s = math.cos(turn), math.sin(turn)
        dx = held.offset[0] * c - held.offset[1] * s
        dy = held.offset[0] * s + held.offset[1] * c
        x, y = lip[0] + dx, lip[1] + dy
        kind = self.cell.kinds[held.name]
        bottom = max(lip[2] + held.press_mm - kind.height, self._floor(held.name, x, y))
        self.cell.set_brick(
            held.name,
            (x / 1000.0, y / 1000.0, bottom / 1000.0),
            yaw_quat(held.yaw + angle - held.angle),
        )

    def _try_grip(self):
        """Grips the highest brick on the table whose flat top the lip lands on within its cup room."""
        lip, angle = self._tool()
        found = []
        for name in self.on_table:
            centre, yaw, tilt = self.pose(name)
            kind = self.cell.kinds[name]
            top = centre[2] + kind.height
            if grips(lip, centre, yaw, top, kind, tilt):
                found.append((top, name, centre, yaw))
        if not found:
            return
        top, name, centre, yaw = max(found, key=lambda row: row[0])
        self.held = Held(
            name, centre[:2] - lip[:2], min(top - lip[2], 35.0), angle, yaw
        )
        self._collide(name, False)

    def _floor(self, name, x, y) -> float:
        """The lowest WORLD z the held brick's bottom may reach: the sheet, or the stud tops under it."""
        held = self.cell.kinds[name]
        tops = [
            brick.top + self.cell.kinds[other].stud_height
            for other in self.on_table
            if other != name
            for brick in [self.truth_of(other)]
            if math.dist((x, y), (brick.x, brick.y))
            < (held.footprint[0] + self.cell.kinds[other].footprint[0]) / 2
        ]
        return SHEET_Z + max([0.0, *tops])

    def _release(self):
        """Lets the brick go 0.5 mm above whatever it would rest on, so gravity decides whether it seats."""
        name, self.held = self.held.name, None
        centre, yaw, _ = self.pose(name)
        bottom = max(
            centre[2], self._floor(name, centre[0], centre[1]) + RELEASE_ABOVE_MM
        )
        self._collide(name, True)
        self.cell.set_brick(
            name,
            (centre[0] / 1000.0, centre[1] / 1000.0, bottom / 1000.0),
            yaw_quat(yaw),
        )
        self.settle(90)

    def _collide(self, name, on: bool):
        """The carried brick is teleported with the cup, so its collision stays off until it is let go."""
        model = self.cell.model
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        for i in range(model.ngeom):
            if model.geom_bodyid[i] == bid:
                model.geom_contype[i] = 1 if on else 0
                model.geom_conaffinity[i] = 1 if on else 0
