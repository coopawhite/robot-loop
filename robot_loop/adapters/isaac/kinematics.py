"""Forward and inverse kinematics of the LR Mate's cup tip, read from the cell URDF, in fanuc_world metres."""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np

JOINTS = [f"joint_{i}" for i in range(1, 7)]


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(y),
        math.sin(y),
    )
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def axis_angle(axis, q):
    x, y, z = axis
    c, s, v = math.cos(q), math.sin(q), 1 - math.cos(q)
    return np.array(
        [
            [c + x * x * v, x * y * v - z * s, x * z * v + y * s],
            [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
            [z * x * v - y * s, z * y * v + x * s, c + z * z * v],
        ]
    )


def frame(xyz, rpy):
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(*rpy)
    t[:3, 3] = xyz
    return t


@dataclass(frozen=True)
class Arm:
    """The six revolute joints from fanuc_world to cup_tip: a fixed transform before each joint, then one after the last."""

    before: tuple  # 4x4 fixed transform ahead of each joint
    axes: tuple  # unit axis of each joint in its own frame
    lower: np.ndarray
    upper: np.ndarray
    tip: np.ndarray  # link_6 to cup_tip

    def fk(self, q) -> np.ndarray:
        t = np.eye(4)
        for b, a, qi in zip(self.before, self.axes, q):
            t = t @ b
            t[:3, :3] = t[:3, :3] @ axis_angle(a, qi)
        return t @ self.tip

    def jacobian(self, q):
        t = np.eye(4)
        origins, axes = [], []
        for b, a, qi in zip(self.before, self.axes, q):
            t = t @ b
            origins.append(t[:3, 3].copy())
            axes.append(t[:3, :3] @ np.asarray(a))
            t[:3, :3] = t[:3, :3] @ axis_angle(a, qi)
        end = (t @ self.tip)[:3, 3]
        j = np.zeros((6, 6))
        for i, (o, z) in enumerate(zip(origins, axes)):
            r = end - o
            j[:3, i] = (
                z[1] * r[2] - z[2] * r[1],
                z[2] * r[0] - z[0] * r[2],
                z[0] * r[1] - z[1] * r[0],
            )
            j[3:, i] = z
        return j


def load_arm(urdf_path) -> Arm:
    joints = {j.get("name"): j for j in ET.parse(urdf_path).getroot().findall("joint")}

    def origin(j):
        o = j.find("origin")
        xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
        return frame(xyz, rpy)

    # fanuc_world sits on base_link, so the first joint's offset is taken relative to it.
    before = [
        np.linalg.inv(origin(joints["base_link-fanuc_world"]))
        @ origin(joints["joint_1"])
    ]
    before += [origin(joints[n]) for n in JOINTS[1:]]
    axes = tuple(
        tuple(float(v) for v in joints[n].find("axis").get("xyz").split())
        for n in JOINTS
    )
    limit = lambda n, k: float(joints[n].find("limit").get(k))
    by_child = {j.find("child").get("link"): j for j in joints.values()}
    tip, link = np.eye(4), "cup_tip"
    while link != "link_6":
        j = by_child[link]
        tip, link = origin(j) @ tip, j.find("parent").get("link")
    return Arm(
        before=tuple(before),
        axes=axes,
        lower=np.array([limit(n, "lower") for n in JOINTS]),
        upper=np.array([limit(n, "upper") for n in JOINTS]),
        tip=tip,
    )


def tool_down(angle_deg: float) -> np.ndarray:
    """The cup's orientation pointing straight down, turned by angle about the vertical: FANUC W 180, P 0, R angle."""
    return rpy_matrix(math.pi, 0.0, math.radians(angle_deg))


def rotation_error(current, target):
    r = target @ current.T
    angle = math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2)))
    if angle < 1e-9:
        return np.zeros(3)
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    if math.sin(angle) < 1e-6:
        # Half-turn: take the axis from the symmetric part.
        axis = np.sqrt(np.maximum((np.diag(r) + 1) / 2, 0))
        return axis * angle
    return v / (2 * math.sin(angle)) * angle


def ik(arm: Arm, position, rotation, seed, iterations=200, tol_m=1e-5, tol_rad=1e-4):
    """Joint angles that put the cup tip at position with rotation, or None when the solver cannot get there within joint limits."""
    q = np.array(seed, dtype=float)
    for _ in range(iterations):
        t = arm.fk(q)
        err = np.concatenate(
            [np.asarray(position) - t[:3, 3], rotation_error(t[:3, :3], rotation)]
        )
        if np.linalg.norm(err[:3]) < tol_m and np.linalg.norm(err[3:]) < tol_rad:
            return q if np.all(q >= arm.lower) and np.all(q <= arm.upper) else None
        j = arm.jacobian(q)
        step = j.T @ np.linalg.solve(j @ j.T + 1e-4 * np.eye(6), err)
        q = q + np.clip(step, -0.3, 0.3)
    return None
