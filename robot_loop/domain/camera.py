"""A webcam's lens and pose, and the geometry that puts what it sees back at the right height.

Positions are robot WORLD millimetres. Camera axes follow OpenCV: x right, y down, z forward.
"""

import math
from dataclasses import dataclass

Vec = tuple[float, float, float]


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Pose:
    position: Vec  # the lens centre
    look_at: Vec  # the point on the image centre's ray where it meets the plate
    roll_deg: float = (
        0.0  # turn about the viewing ray; 0 keeps the image's x axis level
    )


@dataclass(frozen=True)
class CameraSetup:
    name: str
    device: int
    width: int
    height: int
    intrinsics: Intrinsics
    pose: Pose
    fps: float | None = None  # the frame rate the webcam granted in this run; camera files don't hold it


def from_fov(width: int, height: int, hfov_deg: float) -> Intrinsics:
    """A distortion-free lens with square pixels, centred, with the given horizontal field of view."""
    f = width / 2 / math.tan(math.radians(hfov_deg) / 2)
    return Intrinsics(f, f, width / 2, height / 2)


C920 = (
    1920,
    1080,
    70.4,
)  # Logitech C920: width, height, horizontal field of view in degrees


def c920(name: str, device: int, pose: Pose) -> CameraSetup:
    """A Logitech C920 at full HD with its published field of view."""
    width, height, hfov = C920
    return CameraSetup(name, device, width, height, from_fov(width, height, hfov), pose)


def from_dict(d: dict) -> CameraSetup:
    i, p = d["intrinsics"], d["pose"]
    return CameraSetup(
        name=d["name"],
        device=d["device"],
        width=d["image_size"][0],
        height=d["image_size"][1],
        intrinsics=Intrinsics(
            i["fx"], i["fy"], i["cx"], i["cy"], tuple(i["distortion"])
        ),
        pose=Pose(tuple(p["position_mm"]), tuple(p["look_at_mm"]), p["roll_deg"]),
    )


def to_dict(c: CameraSetup) -> dict:
    i, p = c.intrinsics, c.pose
    return {
        "name": c.name,
        "device": c.device,
        "image_size": [c.width, c.height],
        "intrinsics": {
            "fx": round(i.fx, 2),
            "fy": round(i.fy, 2),
            "cx": round(i.cx, 2),
            "cy": round(i.cy, 2),
            "distortion": list(i.distortion),
        },
        "pose": {
            "position_mm": [round(v, 1) for v in p.position],
            "look_at_mm": [round(v, 1) for v in p.look_at],
            "roll_deg": round(p.roll_deg, 2),
        },
    }


def _sub(a, b):
    return tuple(p - q for p, q in zip(a, b))


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _dot(a, b):
    return sum(p * q for p, q in zip(a, b))


def _unit(a):
    n = math.sqrt(_dot(a, a))
    return tuple(p / n for p in a)


def _level_axes(forward: Vec) -> tuple[Vec, Vec]:
    """The right and down axes of a camera with no roll; a camera looking straight down keeps WORLD x as right."""
    across = _cross(forward, (0.0, 0.0, 1.0))
    right = _unit(across) if _dot(across, across) > 1e-12 else (1.0, 0.0, 0.0)
    return right, _cross(forward, right)


def axes(pose: Pose) -> tuple[Vec, Vec, Vec]:
    """The camera's right, down and forward axes in WORLD, which are the rows of its WORLD-to-camera rotation."""
    forward = _unit(_sub(pose.look_at, pose.position))
    right0, down0 = _level_axes(forward)
    c, s = math.cos(math.radians(pose.roll_deg)), math.sin(math.radians(pose.roll_deg))
    right = tuple(c * r + s * d for r, d in zip(right0, down0))
    down = tuple(-s * r + c * d for r, d in zip(right0, down0))
    return right, down, forward


def pose_from_axes(position: Vec, right: Vec, forward: Vec, plate_z: float) -> Pose:
    """The pose of a camera at position with the given right and forward axes, aimed at the plate at height plate_z."""
    if forward[2] >= 0:
        raise ValueError("the camera does not look down at the plate")
    s = (plate_z - position[2]) / forward[2]
    look_at = tuple(p + s * f for p, f in zip(position, forward))
    right0, down0 = _level_axes(forward)
    roll = math.degrees(math.atan2(_dot(right, down0), _dot(right, right0)))
    return Pose(tuple(position), look_at, roll)


def lift(
    point: tuple[float, float], eye: Vec, plate_z: float, height: float
) -> tuple[float, float]:
    """Where a point the camera at eye sees on the plate really is, if it sits height above the plate."""
    f = (eye[2] - plate_z - height) / (eye[2] - plate_z)
    return (eye[0] + (point[0] - eye[0]) * f, eye[1] + (point[1] - eye[1]) * f)
