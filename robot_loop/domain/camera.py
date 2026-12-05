"""A webcam's lens and pose, the geometry that puts what it sees back at the right height, and the sim's model of what the cameras see.

Positions are robot WORLD millimetres. Camera axes follow OpenCV: x right, y down, z forward.
"""

import math
import random
from dataclasses import dataclass, replace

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


def project(c: CameraSetup, point: Vec) -> tuple[float, float]:
    """The pixel where the camera sees a WORLD point, through the first radial term of its lens distortion."""
    right, down, forward = axes(c.pose)
    d = _sub(point, c.pose.position)
    x, y = _dot(d, right) / _dot(d, forward), _dot(d, down) / _dot(d, forward)
    i = c.intrinsics
    k = 1 + i.distortion[0] * (x * x + y * y)
    return i.cx + i.fx * x * k, i.cy + i.fy * y * k


Homography = tuple[tuple[float, float, float], ...]


def _mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def _solve(a: list[list[float]], b: list[float]) -> list[float]:
    """Solves a x = b by Gaussian elimination with partial pivoting."""
    n = len(b)
    m = [row[:] + [v] for row, v in zip(a, b)]
    for i in range(n):
        p = max(range(i, n), key=lambda r: abs(m[r][i]))
        m[i], m[p] = m[p], m[i]
        for r in range(i + 1, n):
            f = m[r][i] / m[i][i]
            m[r] = [v - f * w for v, w in zip(m[r], m[i])]
    x = [0.0] * n
    for i in reversed(range(n)):
        x[i] = (m[i][n] - sum(m[i][j] * x[j] for j in range(i + 1, n))) / m[i][i]
    return x


def _normaliser(points) -> tuple[Homography, Homography]:
    """A map that centres the points and scales them to about unit size, and its inverse."""
    mx, my = (sum(p[i] for p in points) / len(points) for i in (0, 1))
    s = math.sqrt(sum((p[0] - mx) ** 2 + (p[1] - my) ** 2 for p in points) / len(points)) or 1.0
    return ((1 / s, 0, -mx / s), (0, 1 / s, -my / s), (0, 0, 1)), ((s, 0, mx), (0, s, my), (0, 0, 1))


def homography(pairs: list[tuple[tuple[float, float], tuple[float, float]]]) -> Homography:
    """The homography that maps each pair's first point to its second, best by least squares, as OpenCV's findHomography does."""
    src, _ = _normaliser([a for a, _ in pairs])
    dst, back = _normaliser([b for _, b in pairs])
    rows, rhs = [], []
    for a, b in pairs:
        (u, v), (x, y) = apply(src, a), apply(dst, b)
        rows += [[u, v, 1, 0, 0, 0, -u * x, -v * x], [0, 0, 0, u, v, 1, -u * y, -v * y]]
        rhs += [x, y]
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(8)] for i in range(8)]
    atb = [sum(r[i] * v for r, v in zip(rows, rhs)) for i in range(8)]
    h = _solve(ata, atb) + [1.0]
    return _mul(back, _mul((tuple(h[0:3]), tuple(h[3:6]), tuple(h[6:9])), src))


def apply(h: Homography, point: tuple[float, float]) -> tuple[float, float]:
    x, y, w = (r[0] * point[0] + r[1] * point[1] + r[2] for r in h)
    return x / w, y / w


CUP_RADIUS_MM = 21.0  # half the cup's 42 mm lip
LOOK_NOISE_MM = 1.0  # per camera and axis: the real looks' scatter about one fixed shift in session 124350 (#142)


@dataclass(frozen=True)
class Seer:
    """One camera as a batch has it: its lens as it really is, its homography from pixels to the plate, where its file puts the lens, and its own bias."""

    real: CameraSetup
    to_plate: Homography
    eye: Vec
    bias: tuple[float, float] = (0.0, 0.0)


@dataclass(frozen=True)
class Sight:
    """What the cameras see in one batch: each camera, how far off the sheet is registered, and the noise on each look."""

    cameras: tuple[Seer, ...]
    plate_z: float
    centre: tuple[float, float]  # the sheet's centre, which turn and scale are about
    shift: tuple[float, float] = (0.0, 0.0)
    turn_deg: float = 0.0
    scale: float = 1.0
    noise_mm: float = 0.0  # per camera and axis, on each look
    outlier_p: float = 0.0  # the chance that a camera whose view of a brick the cup blocks sees it far off
    outlier_mm: tuple[float, float] = (0.0, 0.0)


def _polar(rng: random.Random, lo: float, hi: float) -> tuple[float, float]:
    size, turn = rng.uniform(lo, hi), rng.uniform(0, 2 * math.pi)
    return size * math.cos(turn), size * math.sin(turn)


def _turn(v: Vec, deg: Vec) -> Vec:
    """v turned about WORLD x, then y, then z by the angles in degrees."""
    for i, a in enumerate(deg):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        j, k = (i + 1) % 3, (i + 2) % 3
        w = list(v)
        w[j], w[k] = c * v[j] - s * v[k], s * v[j] + c * v[k]
        v = tuple(w)
    return v


def _seer(real: CameraSetup, file: CameraSetup, markers, plate_z, bias, jitter) -> Seer:
    """A camera whose homography is fitted to the sheet markers' corners as it really sees them."""
    pairs = [(tuple(v + jitter() for v in project(real, (x, y, plate_z))), (x, y)) for x, y in markers]
    return Seer(real, homography(pairs), file.pose.position, bias)


def _centre(markers) -> tuple[float, float]:
    return tuple(sum(m[i] for m in markers) / len(markers) for i in (0, 1))


def calibrated(cameras: list[CameraSetup], markers: list[tuple[float, float]], plate_z: float, noise_mm: float = 0.0) -> Sight:
    """The cameras exactly as their files have them, on a sheet registered exactly, with only the look noise."""
    seers = tuple(_seer(c, c, markers, plate_z, (0.0, 0.0), lambda: 0.0) for c in cameras)
    return Sight(seers, plate_z, _centre(markers), noise_mm=noise_mm)


def _drawn(rng: random.Random, c: CameraSetup, r: dict, plate_z: float) -> CameraSetup:
    """The camera moved, turned and given a lens within the noise model's camera_locate ranges."""
    right, _, forward = axes(c.pose)
    position = tuple(p + rng.gauss(0, r["extrinsic_position_mm_sigma"]) for p in c.pose.position)
    deg = tuple(rng.gauss(0, r["extrinsic_rotation_deg_sigma"]) for _ in range(3))
    f, off, i = rng.uniform(*r["fx_fy_px"]), r["cx_cy_offset_px"], c.intrinsics
    lens = Intrinsics(
        f, f, i.cx + rng.uniform(-off, off), i.cy + rng.uniform(-off, off), (rng.uniform(*r["k1"]), *i.distortion[1:])
    )
    return replace(c, intrinsics=lens, pose=pose_from_axes(position, _turn(right, deg), _turn(forward, deg), plate_z))


def draw(rng: random.Random, cameras: list[CameraSetup], markers: list[tuple[float, float]], plate_z: float, noise: dict) -> Sight:
    """One batch's cameras, sheet registration and look noise, drawn within the noise model."""
    locate, sheet, find = (noise[k]["randomise"] for k in ("camera_locate", "sheet2robot", "cube_find"))
    shift = tuple(rng.gauss(0, sheet["xy_offset_mm_sigma"]) for _ in range(2))
    seers = tuple(
        _seer(
            _drawn(rng, c, locate, plate_z), c, markers, plate_z,
            _polar(rng, *find["per_camera_bias_mm"]), lambda: rng.gauss(0, locate["corner_noise_px_sigma"]),
        )
        for c in cameras
    )
    return Sight(
        seers, plate_z, _centre(markers), shift, rng.gauss(0, sheet["yaw_deg_sigma"]),
        rng.uniform(*sheet["scale"]), LOOK_NOISE_MM, find["outlier_prob_when_arm_over_cube"],
        tuple(find["outlier_xy_mm"]),
    )


def blocks(cup: Vec, eye: Vec, point: Vec) -> bool:
    """Whether the cup's lip lies within its radius of the line of sight from a lens to a point."""
    d = _sub(point, eye)
    t = max(0.0, min(1.0, _dot(_sub(cup, eye), d) / _dot(d, d)))
    return math.dist(cup, tuple(e + t * v for e, v in zip(eye, d))) <= CUP_RADIUS_MM


def see(s: Sight, x: float, y: float, top: float, cup: Vec, rng: random.Random) -> tuple[float, float]:
    """Where the cameras put a brick whose top's centre is at x, y and top above the plate, with the cup's lip at cup in WORLD.

    Each camera sees the top through its lens, maps it onto the plate with its homography and lifts it from where its file puts the lens; the cameras are averaged."""
    c, t = math.cos(math.radians(s.turn_deg)), math.sin(math.radians(s.turn_deg))
    dx, dy = x - s.centre[0], y - s.centre[1]
    on_sheet = (
        s.centre[0] + s.scale * (c * dx - t * dy) + s.shift[0],
        s.centre[1] + s.scale * (t * dx + c * dy) + s.shift[1],
    )
    found = []
    for cam in s.cameras:
        hidden = s.outlier_p > 0 and blocks(cup, cam.real.pose.position, (x, y, s.plate_z + top))
        px, py = lift(apply(cam.to_plate, project(cam.real, (*on_sheet, s.plate_z + top))), cam.eye, s.plate_z, top)
        ox, oy = _polar(rng, *s.outlier_mm) if hidden and rng.random() < s.outlier_p else (0.0, 0.0)
        found.append((px + cam.bias[0] + ox + rng.gauss(0, s.noise_mm), py + cam.bias[1] + oy + rng.gauss(0, s.noise_mm)))
    return tuple(sum(f[i] for f in found) / len(found) for i in (0, 1))
