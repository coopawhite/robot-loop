"""The measured LR Mate cell in MuJoCo, loaded from the cell URDF."""

from pathlib import Path

import mujoco
import numpy as np

from robot_loop.adapters.isaac.kinematics import JOINTS

URDF = (
    Path(__file__).resolve().parents[3]
    / "vendor/lr_mate_starter/event_2026-12-05/cell/urdf/lrmate200ic5l_cell.urdf"
)
DT = 1 / 120
KP = 40000.0
KV = 400.0
SURFACES = ("plate", "sheet")  # the only cell links blocks collide with


def load(urdf=URDF):
    """A MuJoCo model of the cell with a position drive on each arm joint."""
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
    model = spec.compile()
    model.opt.timestep = DT
    model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    surfaces = {
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name) for name in SURFACES
    }
    for i in range(model.ngeom):
        if model.geom_bodyid[i] not in surfaces:
            model.geom_contype[i] = 0
            model.geom_conaffinity[i] = 0
    return model, mujoco.MjData(model)


class Cell:
    """The compiled cell. Positions from `frame_m` are in fanuc_world metres."""

    def __init__(self, urdf=URDF):
        self.model, self.data = load(urdf)
        self.world = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "fanuc_world"
        )

    def frame_m(self, name) -> np.ndarray:
        bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)
        rotation = self.data.xmat[self.world].reshape(3, 3)
        return rotation.T @ (self.data.xpos[bid] - self.data.xpos[self.world])

    def joints(self) -> np.ndarray:
        return np.array(self.data.qpos[:6], dtype=float)

    def set_targets(self, q) -> None:
        self.data.ctrl[:] = q

    def set_pose(self, q) -> None:
        self.data.qpos[:] = q
        self.data.qvel[:] = 0
        self.data.ctrl[:] = q
        mujoco.mj_forward(self.model, self.data)

    def step(self) -> None:
        mujoco.mj_step(self.model, self.data)
