"""The measured LR Mate cell in MuJoCo: the URDF arm and the four CAD bricks."""

import json
from pathlib import Path

import mujoco
import numpy as np

from robot_loop.adapters import block_file
from robot_loop.adapters.isaac.kinematics import JOINTS

ROOT = Path(__file__).resolve().parents[3]
URDF = (
    ROOT / "vendor/lr_mate_starter/event_2026-12-05/cell/urdf/lrmate200ic5l_cell.urdf"
)
PARTS = ROOT / "vendor/lr_mate_starter/event_2026-12-05/cad/parts.json"
DT = 1 / 120
KP = 400_000.0  # the cup then settles within about 0.05 mm
KV = 2000.0
SURFACES = ("plate", "sheet")  # the only cell links blocks collide with
CAMERA_FOVY = 42.185
FRAME = (1080, 1920)  # the camera files are 1920x1080; the default framebuffer is 640
# Paint that stays inside the vision bands while the dome runs from 900 to 1300.
BRICK_RGB = {
    "yellow": (0.42, 0.20, 0.0, 1.0),
    "khaki": (0.26, 0.22, 0.18, 1.0),
}
LIGHT = (900.0, 1300.0)
# Measured poses in the MuJoCo world, USD camera convention, from the cell notes.
CAMERAS = {
    "cam_a": ([0.0447, 0.7264, 0.7880], [0.14871, 0.02655, 0.25003, 0.95638]),
    "cam_b": ([-0.4210, 0.7201, 0.8026], [0.23684, 0.0606, -0.24281, -0.93876]),
}


def _meshes(spec, part_dir, part) -> list[str]:
    names = []
    for i, path in enumerate(sorted(part_dir.glob(f"{part}_c*.obj"))):
        mesh = f"{part}_{i}"
        spec.add_mesh(name=mesh, file=str(path.resolve()), scale=[0.001, 0.001, 0.001])
        names.append(mesh)
    return names


def _add_bricks(spec, kinds):
    facts = json.loads(PARTS.read_text())["parts"]
    meshes = {}
    for name, kind in kinds.items():
        part_dir = ROOT / Path(kind.mesh).parent
        part = part_dir.name
        fact = facts[part]
        if part not in meshes:
            meshes[part] = _meshes(spec, part_dir, part)
        body = spec.worldbody.add_body(name=name)
        body.add_freejoint(name=f"{name}_free")
        com = fact["centre_of_mass_mm"]["typical"]
        inertia = fact["inertia_about_com"]["typical"]
        body.mass = kind.mass / 1000.0
        body.ipos = [c / 1000.0 for c in com]
        body.inertia = [inertia[0][0], inertia[1][1], inertia[2][2]]
        # A margin here stacks at every joint. With none, the studs seat on the faces.
        friction = fact["friction"]["on_PLA"]["static"]
        rgba = BRICK_RGB.get(kind.colour, (0.5, 0.5, 0.5, 1.0))
        for mesh in meshes[part]:
            geom = body.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh)
            geom.rgba[:] = rgba
            geom.condim = 3
            geom.friction = [friction, 0.005, 0.0001]
            geom.density = 0
            geom.margin = 0
            geom.solref = [0.01, 1]


def _marker_sheet(spec) -> None:
    """The A3 marker picture on the sheet, so the cameras can find the plate."""
    import cv2

    from robot_loop.adapters.robot.vision import sheet_picture

    path = ROOT / "outputs" / "marker_sheet.png"
    path.parent.mkdir(exist_ok=True)
    if not path.exists():
        cv2.imwrite(str(path), sheet_picture())
    spec.add_texture(
        name="markers",
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        file=str(path.resolve()),
    )
    paper = spec.add_material(name="paper", texuniform=False)
    paper.texrepeat[:] = [1.0, 1.0]
    paper.textures[int(mujoco.mjtTextureRole.mjTEXROLE_RGB)] = "markers"
    # The sheet body's +Z points into the board, so the picture faces the other way.
    quad = spec.add_mesh(name="sheet_picture")
    quad.uservert = [
        -0.21,
        -0.1485,
        0.0,
        0.21,
        -0.1485,
        0.0,
        0.21,
        0.1485,
        0.0,
        -0.21,
        0.1485,
        0.0,
    ]
    quad.userface = [0, 1, 2, 0, 2, 3]
    quad.usertexcoord = [0.0, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0]
    quad.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
    sheet = spec.body("sheet")
    for geom in sheet.geoms:
        geom.rgba[3] = 0.0
    picture = sheet.add_geom(
        name="marker_sheet",
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname="sheet_picture",
        pos=[0.21, 0.1485, -0.0005],
        quat=[0.0, 1.0, 0.0, 0.0],
        material="paper",
    )
    picture.contype = 0
    picture.conaffinity = 0


def load(urdf=URDF):
    """A MuJoCo model of the cell with a position drive on each arm joint and one free body per brick."""
    kinds = block_file.load()
    spec = mujoco.MjSpec.from_file(str(urdf))
    for name in JOINTS:
        joint = spec.joint(name)
        # The URDF effort is the motor rating. The drive is not clamped to it.
        joint.actfrclimited = False
        joint.actgravcomp = True
        act = spec.add_actuator(
            name=f"pos_{name}",
            target=name,
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
            dyntype=mujoco.mjtDyn.mjDYN_NONE,
            gaintype=mujoco.mjtGain.mjGAIN_FIXED,
            biastype=mujoco.mjtBias.mjBIAS_AFFINE,
        )
        act.gainprm[0] = KP
        act.biasprm[1] = -KP
        act.biasprm[2] = -KV
    _add_bricks(spec, kinds)
    _marker_sheet(spec)
    spec.visual.global_.offwidth = FRAME[1]
    spec.visual.global_.offheight = FRAME[0]
    for name, (pos, quat) in CAMERAS.items():
        spec.worldbody.add_camera(name=name, pos=pos, quat=quat, fovy=CAMERA_FOVY)
    spec.worldbody.add_light(
        name="dome", pos=[0.0, 0.0, 1.5], dir=[0.0, 0.0, -1.0], castshadow=False
    )
    model = spec.compile()
    model.opt.timestep = DT
    model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    keep = set(SURFACES) | set(kinds)
    for i in range(model.ngeom):
        body = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[i])
        if body not in keep:
            model.geom_contype[i] = 0
            model.geom_conaffinity[i] = 0
    return model, mujoco.MjData(model), kinds


class Cell:
    """The compiled cell. Frame and brick positions are in fanuc_world, metres and millimetres as named."""

    def __init__(self, urdf=URDF):
        self.model, self.data, self.kinds = load(urdf)
        self.world = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "fanuc_world"
        )
        mujoco.mj_forward(self.model, self.data)
        self.origin = self.data.xpos[self.world].copy()
        self.brick_adr = {}
        self.brick_dof = {}
        for name in self.kinds:
            joint = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, f"{name}_free"
            )
            self.brick_adr[name] = int(self.model.jnt_qposadr[joint])
            self.brick_dof[name] = int(self.model.jnt_dofadr[joint])
        self.cameras = {}
        for name in CAMERAS:
            cid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, name)
            self.cameras[name] = (
                cid,
                self.model.cam_pos[cid].copy(),
                self.model.cam_quat[cid].copy(),
            )
        self.light = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_LIGHT, "dome")
        self._renderer = None
        self.park()

    def pictures(self) -> dict[str, np.ndarray]:
        """One RGB frame from each measured camera, at the camera files' size."""
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, *FRAME)
        frames = {}
        for name in CAMERAS:
            self._renderer.update_scene(self.data, camera=name)
            frames[name] = self._renderer.render().copy()
        return frames

    def frame_m(self, name) -> np.ndarray:
        bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)
        rotation = self.data.xmat[self.world].reshape(3, 3)
        return rotation.T @ (self.data.xpos[bid] - self.data.xpos[self.world])

    def joints(self) -> np.ndarray:
        return np.array(self.data.qpos[:6], dtype=float)

    def set_targets(self, q) -> None:
        self.data.ctrl[:] = q

    def set_pose(self, q) -> None:
        self.data.qpos[:6] = q
        self.data.qvel[:6] = 0
        self.data.ctrl[:] = q
        mujoco.mj_forward(self.model, self.data)

    def step(self) -> None:
        mujoco.mj_step(self.model, self.data)

    def park(self) -> None:
        """Stands every brick clear of the plate, so a pose check does not start with one inside it."""
        for i, name in enumerate(sorted(self.brick_adr)):
            self.set_brick(name, (3.0, 0.5 * i, 0.05), (1.0, 0.0, 0.0, 0.0))

    def set_brick(self, name, world_m, quat) -> None:
        adr = self.brick_adr[name]
        self.data.qpos[adr : adr + 3] = self.origin + np.asarray(world_m, float)
        self.data.qpos[adr + 3 : adr + 7] = quat
        dof = self.brick_dof[name]
        self.data.qvel[dof : dof + 6] = 0
        mujoco.mj_forward(self.model, self.data)

    def brick_world_mm(self, name):
        """The brick origin in fanuc_world millimetres, and its wxyz quaternion."""
        adr = self.brick_adr[name]
        pos = (self.data.qpos[adr : adr + 3] - self.origin) * 1000.0
        return pos, self.data.qpos[adr + 3 : adr + 7].copy()
