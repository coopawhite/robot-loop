"""The simulated arm as a Body: the measured LR Mate cell in Isaac Sim, the four CAD bricks, two cameras at their measured poses.

Build a SimCell once per process, then drive it through its SimBody.
"""

import io
import json
import math
import random
import time
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import numpy as np

from robot_loop.adapters import block_file
from robot_loop.adapters.isaac import cell
from robot_loop.adapters.isaac.kinematics import JOINTS, ik, load_arm, tool_down
from robot_loop.adapters.isaac.touch import (
    PR21,
    SHEET_Z,
    grips,
    inside_limits,
    lip_world,
    straight_line,
)
from robot_loop.adapters.robot import calibration
from robot_loop.adapters.robot.vision import (
    SHEET_H_MM,
    SHEET_W_MM,
    make_vision,
    sheet_picture,
)
from robot_loop.domain import camera
from robot_loop.domain.model import Block, BlockKind, Target
from robot_loop.domain.moves import CUP_GRIP, seats
from robot_loop.domain.physics import Physics, min_press, with_physics
from robot_loop.domain.stack import ON_SPOT_MM, kind_of

NOISE_MODEL = Path("vendor/lr_mate_starter/event_2026-12-05/cell/noise_model.json")
COLOURS = {"yellow": (0.702, 0.332, 0.058), "khaki": (0.209, 0.15, 0.09)}  # linear, so the render reads as the real bricks do on camera
DROP_MM = 1.0  # bricks are set down this far above the sheet
SHEET_X, SHEET_Y = (-327.0, -52.0), (352.0, 528.0)  # brick centres that keep a brick turned up to 30 degrees on the sheet
CAMERAS = ("cam_a", "cam_b")
CAMERA_FILES = Path("calibration/cameras")
CALIBRATION = Path("calibration/robot.json")
SHEET_PICTURE = Path("outputs/marker_sheet.png")
SHEET_LIFT_MM = 0.5  # the marker picture floats this far over the sheet so the two never fight
APERTURE_M = 0.036
DT = 1 / 120
RENDER_TIMEOUT_S = 600.0  # a new session builds its shaders before its first frame, which takes minutes
MOVE_MM_S = 100.0


@dataclass
class Held:
    name: str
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


def usd_orientation(pose: camera.Pose) -> list[float]:
    """The wxyz quaternion that turns a USD camera, which looks along its -Z with +Y up, to the pose."""
    from scipy.spatial.transform import Rotation

    right, down, forward = camera.axes(pose)
    x, y, z, w = Rotation.from_matrix(
        np.column_stack([right, np.negative(down), np.negative(forward)])
    ).as_quat()
    return [float(w), float(x), float(y), float(z)]


def parking(i):
    """A spot on the floor, out of the cameras' view, where brick i waits while it is off the table."""
    return [3.0, 0.5 * i, 0.001]


def seen_angle(kind: BlockKind, yaw):
    """The brick's angle as a camera reports it: a square footprint repeats every 90 degrees, a brick every 180."""
    period = 90.0 if kind.footprint[0] == kind.footprint[1] else 180.0
    return (yaw + period / 2) % period - period / 2


def camera_error(rng: random.Random, path=NOISE_MODEL) -> tuple[float, float]:
    """A hidden camera error in a random direction, as large as the measured marker-to-cup bias."""
    bias = json.loads(Path(path).read_text())["servo"]["measured"]["marker_to_cup_bias"]["per_part_stale_corrected"]
    sizes = [part["magnitude_mm"] for part in bias.values()]
    size, turn = rng.uniform(min(sizes), max(sizes)), rng.uniform(0, 2 * math.pi)
    return round(size * math.cos(turn), 2), round(size * math.sin(turn), 2)


def look_noise_mm(path=NOISE_MODEL) -> tuple[float, float]:
    """The look noise in x and y, in mm, of the starter kit's colour finder."""
    sigma = json.loads(Path(path).read_text())["cube_find"]["randomise"]["per_camera_xy_mm_sigma"]
    return sigma, sigma


def real_camera(rng: random.Random, path=NOISE_MODEL) -> tuple[tuple[float, float], tuple[float, float]]:
    """The real arm's camera error, drawn once per batch around its measured bias, and its look noise in x and y, in mm."""
    real = json.loads(Path(path).read_text())["real_arm"]
    bias, spread, look = real["camera_bias_mm"], real["camera_bias_sigma_mm"], real["look_noise_sigma_mm"]
    error = tuple(round(bias[a] + rng.gauss(0, spread[a]), 2) for a in ("x", "y"))
    return error, (look["x"], look["y"])


class SimCell:
    """The stage: cell, table, light, one prim per brick in blocks.json, both cameras and the arm's kinematics."""

    def __init__(self, urdf=cell.URDF, physics: Physics | None = None):
        """physics, when given, sets each brick's mass, friction and cup room before the first step, and a minimum press per grip."""
        import antioch
        from isaacsim.core.experimental.prims import Articulation, RigidPrim
        from pxr import Gf, UsdLux, UsdShade

        self.world = antioch.world()
        self.world.scene.add_ground_plane()
        self.stage = antioch.stage()
        cell.import_cell(self.stage)
        cell.disable_collisions(self.stage)
        self.light = UsdLux.DomeLight.Define(self.stage, "/World/Light")
        self.light.CreateIntensityAttr(1000)
        self.kinds = block_file.load()
        self.block_prims = {
            name: cell.add_block(self.stage, f"/World/blocks/{name}", k.mesh, parking(i))
            for i, (name, k) in enumerate(sorted(self.kinds.items()))
        }
        for name, prim in self.block_prims.items():
            shader = UsdShade.Shader(prim.GetChild("Looks").GetChild("visual").GetChild("shader"))
            if shader:
                shader.GetInput("diffuseColor").Set(Gf.Vec3f(*COLOURS[self.kinds[name].colour]))
        self.set_physics(physics)
        self.origin = np.array(
            cell.world_matrix(
                cell.find_prim(self.stage, "fanuc_world")
            ).ExtractTranslation()
        )
        import cv2

        cal = calibration.load(CALIBRATION)
        SHEET_PICTURE.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(SHEET_PICTURE), sheet_picture())
        cell.add_marker_sheet(
            self.stage,
            [
                self.stage_point((*cal.to_world(x, y), SHEET_Z + SHEET_LIFT_MM))
                for x, y in ((0, 0), (SHEET_W_MM, 0), (SHEET_W_MM, SHEET_H_MM), (0, SHEET_H_MM))
            ],
            SHEET_PICTURE,
        )
        self.setups = {
            c: camera.from_dict(json.loads((CAMERA_FILES / f"{c}.json").read_text()))
            for c in CAMERAS
        }
        self.camera_poses = {
            c: (self.stage_point(s.pose.position), np.array(usd_orientation(s.pose)))
            for c, s in self.setups.items()
        }
        self.cameras = {c: self._camera(c) for c in CAMERAS}
        self.world.reset()
        self.robot = Articulation(
            str(cell.find_prim(self.stage, "root_joint").GetPath())
        )
        self.blocks = {name: RigidPrim(f"/World/blocks/{name}") for name in self.block_prims}
        self.arm = load_arm(urdf)

    def set_physics(self, physics: Physics | None) -> None:
        """Applies a physics draw to the bricks' prims and to the kinds the suction rule reads; None leaves both as built."""
        self.physics = physics
        if physics is None:
            return
        self.kinds = with_physics(self.kinds, physics)
        for name, prim in self.block_prims.items():
            cell.set_brick_physics(prim, physics.mass_g[name] / 1000.0, physics.static_friction, physics.dynamic_friction)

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

    def render(self, timeout_s=RENDER_TIMEOUT_S):
        """One fresh RGB frame from each camera, as uint8 arrays."""
        frames, stamps = {}, {}
        started = time.monotonic()
        deadline = started + timeout_s
        while time.monotonic() < deadline:
            self.world.step(render=True)
            for name, (_, sensor) in self.cameras.items():
                data, _ = sensor.get_data("rgb")
                if data is not None:
                    a = data.numpy()
                    if a.ndim == 3 and a.max() > 0:
                        frames[name] = a[..., :3].copy()
                        stamps[name] = stamps.get(name, 0) + 1
            if len(frames) == len(self.cameras) and min(stamps.values()) >= 2:
                if time.monotonic() - started > 5:
                    print(f"render waited {time.monotonic() - started:.0f} s for the cameras' frames", flush=True)
                return frames
        raise TimeoutError(f"no rendered frame from the cameras in {timeout_s:.0f} s")


def small_jpeg(rgb, width=640) -> bytes:
    from PIL import Image

    im = Image.fromarray(rgb)
    buf = io.BytesIO()
    im.resize((width, round(width * im.height / im.width))).save(
        buf, "JPEG", quality=85
    )
    return buf.getvalue()


class SimBody:
    """The Body port on a SimCell: TOUCH moves, the suction rule, cameras with a hidden error."""

    def __init__(self, sim: SimCell, out="outputs/sim", speed=1.0, rng=None, full_size=True):
        """full_size writes each snapshot's 1080p pictures to out and lists them in shots."""
        self.sim = sim
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.speed = speed
        self.rng = rng or random.Random(0)
        self.camera_error = (0.0, 0.0)
        self.noise_mm = look_noise_mm()
        self.vision = None  # finds the bricks in the rendered frames, once see() is called
        self.on_table: tuple[str, ...] = ()
        self.held: Held | None = None
        self.full_size = full_size
        self.shots: list[dict[str, Path]] = []
        self.frames: list[dict[str, np.ndarray]] = []  # the last two snapshots
        self.presses: list[float] = []  # the minimum press drawn for each grip, under random physics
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
        """What the real vision finds in the rendered frames after see(), or else every visible brick with the hidden camera error and noise."""
        if self.vision is not None:
            frames = self.sim.render()
            return self.vision([np.ascontiguousarray(frames[c][..., ::-1]) for c in CAMERAS])
        ex, ey = self.camera_error
        return [
            replace(
                b,
                x=round(b.x + ex + self.rng.gauss(0, self.noise_mm[0]), 2),
                y=round(b.y + ey + self.rng.gauss(0, self.noise_mm[1]), 2),
            )
            for b in self.visible()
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
            self._draw_press()
            self._try_grip()
        return "arrived"

    def snapshot(self) -> str:
        frames = self.sim.render()
        self.frames = [*self.frames[-1:], frames]
        if not self.full_size:
            return ""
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

    def camera_setups(self):
        return tuple(self.sim.setups.values())

    def images(self) -> dict[str, bytes]:
        return {
            f"{when}-{cam}.jpg": small_jpeg(rgb)
            for when, frames in zip(("before", "after"), self.frames)
            for cam, rgb in frames.items()
        }

    # Scene control for scenarios.

    def see(self) -> None:
        """Makes look find the bricks with the real vision in both cameras' rendered frames, read through the camera files."""
        self.vision = make_vision(calibration.load(CALIBRATION), [self.sim.setups[c] for c in CAMERAS], self.sim.kinds)

    def _draw_press(self) -> None:
        """Sets the next grip's minimum press from the physics draw; nominal physics leaves the kinds alone."""
        if self.sim.physics is None:
            return
        self.presses.append(min_press(self.sim.physics, len(self.presses)))
        self.sim.kinds = with_physics(self.sim.kinds, self.sim.physics, self.presses[-1])

    def visible(self) -> list[Block]:
        """The true pose of every brick on the table that no other brick or the cup hides."""
        held = self.held.name if self.held else None
        bricks = {n: self.truth_of(n) for n in self.on_table if n != held}
        return [
            b
            for n, b in bricks.items()
            if not any(
                o.top > b.top and math.dist((o.x, o.y), (b.x, b.y)) <= ON_SPOT_MM for m, o in bricks.items() if m != n
            )
        ]

    def randomise(self, rng: random.Random) -> tuple[Target, dict]:
        """Sets one random brick, light and camera pose, and returns a random target and the true poses."""
        x, y = SHEET_X, SHEET_Y
        self.set_scene([(rng.choice(sorted(self.sim.blocks)), rng.uniform(*x), rng.uniform(*y), rng.uniform(-30, 30))])
        self.vary(rng)
        return Target(round(rng.uniform(*x), 1), round(rng.uniform(*y), 1)), self.truth()

    def scatter(self, spots: tuple[Target, ...], rng: random.Random) -> None:
        """Stands every brick on its own free spot, in a random order."""
        names = sorted(self.sim.blocks)
        self.set_scene([(n, s.x, s.y, s.angle) for n, s in zip(names, rng.sample(list(spots), len(names)))])

    def vary(self, rng: random.Random) -> None:
        """Sets a random camera pose, and a random light unless see() has fixed it, as the real cameras' colour lock does."""
        if self.vision is None:
            self.set_lighting(rng.uniform(400, 2000))
        self.set_camera_offset([rng.uniform(-10, 10) for _ in range(3)], [rng.uniform(-1, 1) for _ in range(3)])

    def set_scene(self, bricks: list[tuple[str, float, float, float]]):
        """Puts each named brick on the table at WORLD x, y (mm) turned by angle, and parks the rest."""
        if self.held is not None:
            self._kinematic(self.held.name, False)
        self.held = None
        at = {name: (x, y, angle) for name, x, y, angle in bricks}
        for i, name in enumerate(sorted(self.sim.blocks)):
            if name in at:
                x, y, angle = at[name]
                self.place(name, x, y, SHEET_Z + DROP_MM, angle)
            else:
                self._put(name, parking(i), [1, 0, 0, 0])
        self.on_table = tuple(sorted(at))
        self.settle(60)

    def place(self, name, x, y, bottom_z, angle):
        """Puts a brick's bottom face centre at WORLD x, y, bottom_z (mm) turned by angle, leaving the others where they are."""
        self._put(name, self.sim.stage_point((x, y, bottom_z)).tolist(), yaw_quat(angle))

    def pose(self, name):
        """A brick's bottom face centre in WORLD mm, its yaw and its tilt from upright in degrees."""
        positions, orientations = self.sim.blocks[name].get_world_poses()
        return (
            self.sim.world_mm(positions.numpy()[0]),
            *quat_yaw_tilt(orientations.numpy()[0]),
        )

    def set_lighting(self, intensity):
        self.sim.light.GetIntensityAttr().Set(float(intensity))

    def set_camera_offset(self, shift_mm, turn_deg):
        """Moves both cameras from their measured poses by shift_mm (x, y, z) and turns them by turn_deg about each axis."""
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

    def truth_of(self, name) -> Block:
        """A brick's true pose, in the same terms the cameras report."""
        k = self.sim.kinds[name]
        bottom, yaw, tilt = self.pose(name)
        top = bottom[2] + k.height * math.cos(math.radians(tilt)) - SHEET_Z
        return Block(
            k.colour,
            kind_of(name),
            round(float(bottom[0]), 2),
            round(float(bottom[1]), 2),
            round(seen_angle(k, yaw), 2),
            round(float(top), 2),
        )

    def truth(self) -> dict:
        """Every brick on the table by its name in blocks.json, which stays the same while twins look alike."""
        return {name: asdict(self.truth_of(name)) for name in self.on_table}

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

    def _put(self, name, position, orientation):
        prim = self.sim.blocks[name]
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
        x, y = lip[0] + dx, lip[1] + dy
        bottom = (x, y, max(lip[2] + h.press_mm - self.sim.kinds[h.name].height, self._floor(h.name, x, y)))
        prim = self.sim.blocks[h.name]
        prim.set_world_poses(
            positions=[self.sim.stage_point(bottom).tolist()],
            orientations=[yaw_quat(h.yaw + angle - h.angle)],
        )

    def _try_grip(self):
        """Grips the highest brick on the table whose flat top the lip lands on within its cup room."""
        lip, angle = self._tool()
        found = []
        for name in self.on_table:
            positions, orientations = self.sim.blocks[name].get_world_poses()
            centre = self.sim.world_mm(positions.numpy()[0])  # the bottom face's centre
            yaw, tilt = quat_yaw_tilt(orientations.numpy()[0])
            k = self.sim.kinds[name]
            top = centre[2] + k.height
            if grips(lip, centre, yaw, top, k, tilt):
                found.append((top, name, centre, yaw))
        if not found:
            return
        top, name, centre, yaw = max(found, key=lambda f: f[0])
        self.held = Held(name, centre[:2] - lip[:2], min(top - lip[2], 35.0), angle, yaw)
        self._kinematic(name, True)

    def _floor(self, name, x, y) -> float:
        """The lowest WORLD z the held brick's bottom may reach at x, y: the sheet, or the stud tops of a brick under it."""
        held = self.sim.kinds[name]
        tops = [
            b.top + self.sim.kinds[other].stud_height
            for other in self.on_table
            if other != name
            for b in [self.truth_of(other)]
            if math.dist((x, y), (b.x, b.y)) < (held.footprint[0] + self.sim.kinds[other].footprint[0]) / 2
        ]
        return SHEET_Z + max([0.0, *tops])

    def _support(self, name, x, y):
        """The highest brick under (x, y), as (distance, centre x, centre y, body top above the sheet), or None on the sheet."""
        held = self.sim.kinds[name]
        found = []
        for other in self.on_table:
            if other == name:
                continue
            b = self.truth_of(other)
            reach = (held.footprint[0] + self.sim.kinds[other].footprint[0]) / 2
            dist = math.dist((x, y), (b.x, b.y))
            if dist < reach:
                found.append((b.top, dist, b.x, b.y))
        if not found:
            return None
        top, dist, sx, sy = max(found)
        return dist, sx, sy, top

    def _release(self):
        """Lets the brick go. Within the stud capture it seats, centred, on the brick below; further across that brick it rests on the studs."""
        name, self.held = self.held.name, None
        positions, orientations = self.sim.blocks[name].get_world_poses()
        x, y, z = self.sim.world_mm(positions.numpy()[0])
        support = self._support(name, x, y)
        if support is not None and seats(support[0]):
            _, sx, sy, top = support
            bottom = (sx, sy, SHEET_Z + top)
        else:
            bottom = (x, y, max(z, self._floor(name, x, y) + 0.5))
        self.sim.blocks[name].set_world_poses(
            positions=[self.sim.stage_point(bottom).tolist()], orientations=[orientations.numpy()[0].tolist()]
        )
        self._kinematic(name, False)
        self.sim.blocks[name].set_velocities(linear_velocities=[[0, 0, 0]], angular_velocities=[[0, 0, 0]])
        self.settle(90)

    def _kinematic(self, name, on: bool):
        """Turns the brick's rigid body kinematic, so the cup drives it and it pushes the bricks it meets."""
        from pxr import Usd, UsdPhysics

        for p in Usd.PrimRange(self.sim.block_prims[name]):
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(p).CreateKinematicEnabledAttr(on)
