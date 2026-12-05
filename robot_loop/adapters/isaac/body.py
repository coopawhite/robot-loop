"""The simulated arm as a Body: the measured LR Mate cell in Isaac Sim, one CAD block at a time, two cameras at their measured poses.

Build a SimCell once per process, then drive it through its SimBody.
"""

import io
import json
import math
import random
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import numpy as np

from robot_loop.adapters.isaac import cell
from robot_loop.adapters.isaac.kinematics import JOINTS, ik, load_arm, tool_down
from robot_loop.adapters.isaac.touch import (
    BLOCKS,
    PLATE_Z,
    PR21,
    grips,
    inside_limits,
    lip_world,
    straight_line,
)
from robot_loop.domain import camera
from robot_loop.domain.model import Block, Target
from robot_loop.domain.moves import CUP_GRIP

COLOURS = {  # the 5 December table, from cad/parts.json
    "tan": (0.627, 0.494, 0.306),
    "white": (0.95, 0.94, 0.9),
    "green": (0.1, 0.7, 0.15),
    "orange": (0.95, 0.45, 0.05),
}
PARTS = {
    "cube": "A_cube_60",
    "brick_2x4": "D2_brick_2x4",
    "brick_2x3": "D1_brick_2x3",
    "cap_2x2": "D4_cap_2x2",
}
DROP_MM = 6.0  # blocks are set down this far above the plate, clearing the 5 mm sheet
CAMERAS = ("cam_a", "cam_b")
CAMERA_FILES = Path("calibration/cameras")
APERTURE_M = 0.036
DT = 1 / 120
MOVE_MM_S = 100.0


@dataclass
class Held:
    kind: str
    offset: np.ndarray  # block centre minus cup lip, in WORLD mm, at the grip angle
    press_mm: float  # how far the block's top sits above the lip
    angle: float  # tool angle at the grip
    yaw: float  # block yaw at the grip


def yaw_quat(deg):
    h = math.radians(deg) / 2
    return [math.cos(h), 0.0, 0.0, math.sin(h)]


def quat_yaw_tilt(q):
    """Yaw in degrees and tilt of the block's up axis from vertical in degrees, for a wxyz quaternion."""
    w, x, y, z = q
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    up_z = 1 - 2 * (x * x + y * y)
    return yaw, math.degrees(math.acos(max(-1.0, min(1.0, up_z))))


def parking(i, kind):
    """A spot on the floor, out of the cameras' view, where block i waits while another is in use."""
    return [3.0, 0.5 * i, 0.001]


def seen_angle(kind, yaw):
    """The block's angle as a camera reports it: a cube repeats every 90 degrees, a brick every 180."""
    period = 90.0 if BLOCKS[kind][0][0] == BLOCKS[kind][0][1] else 180.0
    return (yaw + period / 2) % period - period / 2


class SimCell:
    """The stage: cell, table, light, one block per kind, both cameras and the arm's kinematics."""

    def __init__(self, urdf=cell.URDF):
        import antioch
        from isaacsim.core.experimental.prims import Articulation, RigidPrim
        from pxr import UsdLux

        self.world = antioch.world()
        self.world.scene.add_ground_plane()
        self.stage = antioch.stage()
        cell.import_cell(self.stage)
        cell.disable_collisions(self.stage)
        self.light = UsdLux.DomeLight.Define(self.stage, "/World/Light")
        self.light.CreateIntensityAttr(1000)
        self.block_prims = {
            kind: cell.add_block(
                self.stage, f"/World/blocks/{kind}", PARTS[kind], parking(i, kind)
            )
            for i, kind in enumerate(BLOCKS)
        }
        self.origin = np.array(
            cell.world_matrix(
                cell.find_prim(self.stage, "fanuc_world")
            ).ExtractTranslation()
        )
        self.setups = {
            c: camera.from_dict(json.loads((CAMERA_FILES / f"{c}.json").read_text()))
            for c in CAMERAS
        }
        self.camera_poses = {c: self._measured_pose(c) for c in CAMERAS}
        self.cameras = {c: self._camera(c) for c in CAMERAS}
        self.world.reset()
        self.robot = Articulation(
            str(cell.find_prim(self.stage, "base_link").GetPath())
        )
        self.blocks = {kind: RigidPrim(f"/World/blocks/{kind}") for kind in BLOCKS}
        self.arm = load_arm(urdf)

    def _measured_pose(self, name):
        """Stage position and wxyz orientation of the URDF's measured USD camera frame, which looks along its -Z."""
        m = cell.world_matrix(cell.find_prim(self.stage, f"{name}_usd"))
        q = m.ExtractRotationQuat()
        return np.array(m.ExtractTranslation()), np.array(
            [q.GetReal(), *q.GetImaginary()]
        )

    def _camera(self, name):
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera

        pos, quat = self.camera_poses[name]
        cam = RtxCamera(
            f"/World/{name}", positions=[pos.tolist()], orientations=[quat.tolist()]
        )
        s = self.setups[name]
        cam.camera.set_focal_lengths(s.intrinsics.fx * APERTURE_M / s.width)
        cam.camera.set_apertures(
            horizontal_apertures=APERTURE_M,
            vertical_apertures=APERTURE_M
            * s.height
            * s.intrinsics.fx
            / (s.intrinsics.fy * s.width),
        )
        # The camera sits inside its pole's top, so near clipping starts past it.
        cam.camera.set_clipping_ranges(0.1, 100.0)
        return cam, CameraSensor(
            cam, resolution=(s.height, s.width), annotators=["rgb"]
        )

    def stage_point(self, world_mm):
        return self.origin + np.asarray(world_mm, float) / 1000.0

    def world_mm(self, stage_m):
        return (np.asarray(stage_m, float) - self.origin) * 1000.0

    def render(self, max_frames=600):
        """One fresh RGB frame from each camera, as uint8 arrays."""
        frames, stamps = {}, {}
        for _ in range(max_frames):
            self.world.step(render=True)
            for name, (_, sensor) in self.cameras.items():
                data, _ = sensor.get_data("rgb")
                if data is not None:
                    a = data.numpy()
                    if a.ndim == 3 and a.max() > 0:
                        frames[name] = a[..., :3].copy()
                        stamps[name] = stamps.get(name, 0) + 1
            if len(frames) == len(self.cameras) and min(stamps.values()) >= 2:
                return frames
        raise TimeoutError("no rendered frame from the cameras")


def small_jpeg(path, width=640) -> bytes:
    from PIL import Image

    im = Image.open(path)
    buf = io.BytesIO()
    im.resize((width, round(width * im.height / im.width))).save(
        buf, "JPEG", quality=85
    )
    return buf.getvalue()


class SimBody:
    """The Body port on a SimCell: TOUCH moves, the suction rule, cameras with a hidden error."""

    def __init__(self, sim: SimCell, out="outputs/sim", speed=1.0, rng=None):
        self.sim = sim
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.speed = speed
        self.rng = rng or random.Random(0)
        self.camera_error = (0.0, 0.0)
        self.noise_mm = 0.5
        self.active = None
        self.held: Held | None = None
        self.shots: list[dict[str, Path]] = []
        self.lip = np.array(lip_world(PR21["x"], PR21["y"], 100.0))
        self.angle = 0.0
        j1 = math.atan2(PR21["y"], PR21["x"])
        self.q = ik(
            sim.arm,
            self.lip / 1000.0,
            tool_down(0.0),
            [j1, -0.1, -1.0, 0.0, -0.68, -j1],
        )
        self._teleport(self.q)

    # The Body port.

    def look(self) -> list[Block]:
        if self.active is None or self.held is not None:
            return []
        b = self.truth()
        ex, ey = self.camera_error
        return [
            replace(
                b,
                x=round(b.x + ex + self.rng.gauss(0, self.noise_mm), 2),
                y=round(b.y + ey + self.rng.gauss(0, self.noise_mm), 2),
            )
        ]

    def move(self, x, y, height, cup, angle) -> str:
        if not inside_limits(x, y, height, angle):
            return "rejected"
        end = np.array(lip_world(x, y, height))
        path = straight_line(self.sim.arm, self.lip, self.angle, end, angle, self.q)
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
        frames = self.sim.render()
        from PIL import Image

        n = len(self.shots)
        shot = {}
        for name, rgb in frames.items():
            path = self.out / f"shot-{n:05d}-{name}.jpg"
            Image.fromarray(rgb).save(path, quality=90)
            shot[name] = path
        self.shots.append(shot)
        return str(shot["cam_a"])

    def state(self) -> dict:
        x, y, z = (round(float(v), 2) for v in self.lip)
        return {
            "tool": {"x": x, "y": y, "z": z, "w": 180.0, "p": 0.0, "r": self.angle},
            "joints": {
                "name": JOINTS,
                "position": [round(float(v), 5) for v in self.q],
            },
            "holding": self.held is not None,
        }

    def images(self) -> dict[str, bytes]:
        return {
            f"{when}-{cam}.jpg": small_jpeg(path)
            for when, shot in zip(("before", "after"), self.shots[-2:])
            for cam, path in shot.items()
        }

    # Scene control for scenarios.

    def randomise(self, rng: random.Random) -> tuple[Target, dict]:
        """Sets a random block, light and camera pose, and returns a random target and the block's true pose."""
        self.set_block(
            rng.choice(list(BLOCKS)),
            rng.choice(list(COLOURS)),
            rng.uniform(-330, -80),
            rng.uniform(220, 400),
            rng.uniform(-30, 30),
        )
        self.set_lighting(rng.uniform(400, 2000))
        self.set_camera_offset(
            [rng.uniform(-10, 10) for _ in range(3)],
            [rng.uniform(-1, 1) for _ in range(3)],
        )
        return Target(
            round(rng.uniform(-330, -80), 1), round(rng.uniform(540, 640), 1)
        ), asdict(self.truth())

    def set_block(self, kind, colour, x, y, angle):
        """Puts one block of kind on the table at WORLD x, y (mm) turned by angle, and parks the others."""
        from pxr import Gf, UsdShade

        self.held = None
        for i, k in enumerate(self.sim.blocks):
            if k == kind:
                self.place(k, x, y, PLATE_Z + DROP_MM, angle)
            else:
                self._put(k, parking(i, k), [1, 0, 0, 0])
        shader = UsdShade.Shader(
            self.sim.block_prims[kind]
            .GetChild("Looks")
            .GetChild("visual")
            .GetChild("shader")
        )
        shader.GetInput("diffuseColor").Set(Gf.Vec3f(*COLOURS[colour]))
        self.active = (kind, colour)
        self.settle(60)

    def place(self, kind, x, y, bottom_z, angle):
        """Puts a block's bottom face centre at WORLD x, y, bottom_z (mm) turned by angle, leaving the others where they are."""
        self._put(
            kind, self.sim.stage_point((x, y, bottom_z)).tolist(), yaw_quat(angle)
        )

    def pose(self, kind):
        """A block's bottom face centre in WORLD mm, its yaw and its tilt from upright in degrees."""
        positions, orientations = self.sim.blocks[kind].get_world_poses()
        return (
            self.sim.world_mm(positions.numpy()[0]),
            *quat_yaw_tilt(orientations.numpy()[0]),
        )

    def set_lighting(self, intensity):
        self.sim.light.GetIntensityAttr().Set(float(intensity))

    def set_camera_offset(self, shift_mm, turn_deg):
        """Moves both cameras from their URDF poses by shift_mm (x, y, z) and turns them by turn_deg about each axis."""
        from scipy.spatial.transform import Rotation

        for name, (cam, _) in self.sim.cameras.items():
            pos, quat = self.sim.camera_poses[name]
            w, x, y, z = quat
            turned = Rotation.from_euler(
                "xyz", turn_deg, degrees=True
            ) * Rotation.from_quat([x, y, z, w])
            qx, qy, qz, qw = turned.as_quat()
            cam.set_world_poses(
                positions=[(pos + np.asarray(shift_mm) / 1000).tolist()],
                orientations=[[qw, qx, qy, qz]],
            )

    def truth(self) -> Block:
        """The active block's true pose, in the same terms the cameras report."""
        kind, colour = self.active
        bottom, yaw, tilt = self.pose(kind)
        size = BLOCKS[kind][0]
        top = bottom[2] + size[2] * math.cos(math.radians(tilt)) - PLATE_Z
        return Block(
            colour,
            kind,
            round(float(bottom[0]), 2),
            round(float(bottom[1]), 2),
            round(seen_angle(kind, yaw), 2),
            round(float(top), 2),
        )

    def cup_tip_mm(self) -> np.ndarray:
        """Where the cup lip is now, from the cup_tip frame on the stage."""
        return self.sim.world_mm(
            cell.world_matrix(
                cell.find_prim(self.sim.stage, "cup_tip")
            ).ExtractTranslation()
        )

    # Internals.

    def _teleport(self, q):
        self.sim.robot.set_dof_positions([q])
        self.sim.robot.set_dof_position_targets([q])
        self.settle(30)

    def _put(self, kind, position, orientation):
        prim = self.sim.blocks[kind]
        prim.set_world_poses(positions=[position], orientations=[orientation])
        prim.set_velocities(
            linear_velocities=[[0, 0, 0]], angular_velocities=[[0, 0, 0]]
        )
        prim.set_enabled_gravities([True])

    def settle(self, steps):
        for _ in range(steps):
            self._step()

    def _step(self):
        if self.held is not None:
            self._carry()
        self.sim.world.step(render=False)

    def _drive(self, path):
        stride = (
            MOVE_MM_S * self.speed * DT / 2.0
        )  # path points per physics step; points are 2 mm apart
        k = 0.0
        while k < len(path) - 1:
            k = min(k + stride, len(path) - 1)
            self.sim.robot.set_dof_position_targets([path[round(k)]])
            self._step()
        target = path[-1]
        for _ in range(240):
            self._step()
            if (
                np.abs(self.sim.robot.get_dof_positions().numpy()[0] - target).max()
                < 1e-3
            ):
                break

    def _tool(self):
        """The cup lip in WORLD mm and the tool angle in degrees, from the arm's measured joints."""
        t = self.sim.arm.fk(self.sim.robot.get_dof_positions().numpy()[0])
        return t[:3, 3] * 1000.0, math.degrees(math.atan2(t[1, 0], t[0, 0]))

    def _carry(self):
        h = self.held
        lip, angle = self._tool()
        turn = math.radians(angle - h.angle)
        c, s = math.cos(turn), math.sin(turn)
        dx, dy = h.offset[0] * c - h.offset[1] * s, h.offset[0] * s + h.offset[1] * c
        size = BLOCKS[h.kind][0]
        bottom = (lip[0] + dx, lip[1] + dy, lip[2] + h.press_mm - size[2])
        prim = self.sim.blocks[h.kind]
        prim.set_world_poses(
            positions=[self.sim.stage_point(bottom).tolist()],
            orientations=[yaw_quat(h.yaw + angle - h.angle)],
        )
        prim.set_velocities(
            linear_velocities=[[0, 0, 0]], angular_velocities=[[0, 0, 0]]
        )

    def _try_grip(self):
        if self.active is None:
            return
        kind = self.active[0]
        prim = self.sim.blocks[kind]
        positions, orientations = prim.get_world_poses()
        centre = self.sim.world_mm(positions.numpy()[0])  # the bottom face's centre
        yaw, tilt = quat_yaw_tilt(orientations.numpy()[0])
        size, room = BLOCKS[kind]
        top = centre[2] + size[2]
        lip, angle = self._tool()
        if grips(lip, centre, top, room, tilt):
            self.held = Held(
                kind, centre[:2] - lip[:2], min(top - lip[2], 35.0), angle, yaw
            )
            prim.set_enabled_gravities([False])

    def _release(self):
        prim = self.sim.blocks[self.held.kind]
        prim.set_enabled_gravities([True])
        prim.set_velocities(
            linear_velocities=[[0, 0, 0]], angular_velocities=[[0, 0, 0]]
        )
        self.held = None
        self.settle(90)
