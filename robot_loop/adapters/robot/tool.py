"""Finds the cup in webcam frames from the tool markers on its bar, and reports its axis and yaw in robot WORLD.

Each marker is placed in WORLD by two cameras, or by one camera and the markers' known height, or by its own pose.
"""

import math
from dataclasses import replace

import cv2
import numpy as np

from robot_loop.adapters.robot.calibration import Calibration, ToolMarkers
from robot_loop.adapters.robot.cameras import lens_matrix, sheet_points
from robot_loop.domain.camera import CameraSetup, axes, pose_from_axes
from robot_loop.domain.servo import Sighting

MIN_SHEET_POINTS = 16  # four sheet markers' corners before a frame refits its camera's pose
MAX_REFIT_PX = 2.0


def detect(frame: np.ndarray) -> dict[int, np.ndarray]:
    """Every DICT_4X4_50 marker in the frame, corners refined to sub-pixel, in ArUco order TL, TR, BR, BL."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), params)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2).astype(float) for i, c in zip(ids.flatten(), corners)}


def projection(c: CameraSetup) -> tuple[np.ndarray, np.ndarray]:
    """The WORLD-to-camera rotation and translation."""
    r = np.array(axes(c.pose))
    return r, -r @ np.array(c.pose.position)


def live(detected: dict[int, np.ndarray], c: CameraSetup, cal: Calibration) -> CameraSetup:
    """The camera with its pose refitted to the sheet markers in the same frame, or as saved when too few show."""
    world, pixels = sheet_points(detected, cal)
    if len(world) < MIN_SHEET_POINTS:
        return c
    k, dist = lens_matrix(c.intrinsics), np.array(c.intrinsics.distortion)
    ok, rvec, tvec = cv2.solvePnP(world, pixels, k, dist)
    projected, _ = cv2.projectPoints(world, rvec, tvec, k, dist)
    if not ok or np.linalg.norm(projected.reshape(-1, 2) - pixels, axis=1).mean() > MAX_REFIT_PX:
        return c
    r, _ = cv2.Rodrigues(rvec)
    return replace(c, pose=pose_from_axes(tuple((-r.T @ tvec).ravel()), tuple(r[0]), tuple(r[2]), cal.plate_z))


def rays(pixels: np.ndarray, c: CameraSetup) -> tuple[np.ndarray, np.ndarray]:
    """The lens centre and the unit WORLD direction of the ray through each pixel."""
    r, _ = projection(c)
    norm = cv2.undistortPoints(
        pixels.reshape(-1, 1, 2), lens_matrix(c.intrinsics), np.array(c.intrinsics.distortion)
    ).reshape(-1, 2)
    d = np.c_[norm, np.ones(len(norm))] @ r
    return np.array(c.pose.position), d / np.linalg.norm(d, axis=1, keepdims=True)


def triangulate(seen: list[tuple[np.ndarray, CameraSetup]]) -> np.ndarray:
    """Each corner's WORLD point closest to its rays from every camera."""
    out = []
    for k in range(4):
        a, b = np.zeros((3, 3)), np.zeros(3)
        for pixels, c in seen:
            origin, d = rays(pixels[k : k + 1], c)
            m = np.eye(3) - np.outer(d[0], d[0])
            a, b = a + m, b + m @ origin
        out.append(np.linalg.solve(a, b))
    return np.array(out)


def on_plane(pixels: np.ndarray, c: CameraSetup, z: float) -> np.ndarray:
    origin, d = rays(pixels, c)
    return origin + d * ((z - origin[2]) / d[:, 2:3])


def own_pose(pixels: np.ndarray, c: CameraSetup, size: float) -> np.ndarray:
    """The marker's corners in WORLD from its own square seen by one camera."""
    h = size / 2
    square = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
    ok, rvec, tvec = cv2.solvePnP(
        square, pixels, lens_matrix(c.intrinsics), np.array(c.intrinsics.distortion), flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    if not ok:
        raise ValueError("solvePnP found no pose")
    in_camera = square @ cv2.Rodrigues(rvec)[0].T + tvec.reshape(1, 3)
    r, t = projection(c)
    return (in_camera - t) @ r


def place(seen: list[tuple[np.ndarray, CameraSetup]], plane_z: float | None, size: float) -> tuple[np.ndarray, str]:
    """A marker's four corners in WORLD and how they were found."""
    if len(seen) >= 2:
        return triangulate(seen), "triangulated"
    pixels, c = seen[0]
    if plane_z is not None:
        return on_plane(pixels, c, plane_z), "one camera at a known height"
    return own_pose(pixels, c, size), "one camera, marker pose"


def flat_axes(x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """A unit x direction in WORLD x and y, and y turned 90 degrees clockwise from it seen from above."""
    ex = x[:2] / np.linalg.norm(x[:2])
    return ex, np.array([ex[1], -ex[0]])


def cup_from(markers: dict[int, np.ndarray], tool: ToolMarkers) -> tuple[float, float, float]:
    """The cup's axis x, y and the bar's yaw in degrees: the midpoint between the markers, from both centres or one
    marker and its offset, plus the measured cup offset turned with the bar."""
    first, second = tool.ids
    centres = {i: corners.mean(axis=0)[:2] for i, corners in markers.items()}
    if len(markers) == 2:
        middle, along = (centres[first] + centres[second]) / 2, centres[second] - centres[first]
    else:
        [(i, corners)] = markers.items()
        ex, ey = flat_axes(corners[1] - corners[0] + corners[2] - corners[3])
        middle = centres[i] + tool.middle[i][0] * ex + tool.middle[i][1] * ey
        along = middle - centres[i] if i == first else centres[i] - middle
    ex, ey = flat_axes(along)
    x, y = middle + tool.cup[0] * ex + tool.cup[1] * ey
    return float(x), float(y), math.degrees(math.atan2(ex[1], ex[0]))


def cup_sighting(
    frames: list[np.ndarray | None], setups: list[CameraSetup], cal: Calibration, cup_tip_z: float
) -> Sighting | None:
    """Where the cup is, from frames paired with their cameras; None when no tool marker is seen or the cup's offset
    from the markers is not measured."""
    tool = cal.tool
    if tool.cup is None:
        return None
    plane_z = None if tool.above_cup_tip_mm is None else cup_tip_z + tool.above_cup_tip_mm
    seen: dict[int, list[tuple[np.ndarray, CameraSetup]]] = {}
    for frame, c in zip(frames, setups):
        if frame is None:
            continue
        detected = detect(frame)
        c = live(detected, c, cal)
        for i in tool.ids:
            if i in detected:
                seen.setdefault(i, []).append((detected[i], c))
    if not seen:
        return None
    placed = {i: place(obs, plane_z, tool.size_mm) for i, obs in seen.items()}
    x, y, yaw = cup_from({i: corners for i, (corners, _) in placed.items()}, tool)
    how = ", ".join(f"{i} {method}" for i, (_, method) in sorted(placed.items()))
    return Sighting(x, y, yaw, how)
