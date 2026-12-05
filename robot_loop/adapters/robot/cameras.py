"""Camera files in calibration/cameras/, one per webcam, and the sheet fits that fill them in.

A camera file holds the webcam's device number, image size, lens and pose in robot WORLD millimetres.
"""

import json
import re
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

from robot_loop.adapters.robot.calibration import Calibration
from robot_loop.adapters.robot.vision import detect_markers, marker_corners
from robot_loop.domain.camera import (
    CameraSetup,
    Intrinsics,
    from_dict,
    pose_from_axes,
    to_dict,
)

FOLDER = Path("calibration/cameras")


def path_for(name: str) -> Path:
    return FOLDER / f"{name}.json"


def load(path) -> CameraSetup:
    return from_dict(json.loads(Path(path).read_text()))


def save(c: CameraSetup, path) -> None:
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(to_dict(c), indent=2)
    Path(path).write_text(
        re.sub(r"\[[^\[\]{}]*\]", lambda m: " ".join(m.group().split()), text) + "\n"
    )


def lens_matrix(i: Intrinsics) -> np.ndarray:
    return np.array([[i.fx, 0, i.cx], [0, i.fy, i.cy], [0, 0, 1]], float)


def sheet_points(
    detected: dict[int, np.ndarray], cal: Calibration
) -> tuple[np.ndarray, np.ndarray]:
    """The corners of every visible sheet marker, as WORLD millimetres and as pixels."""
    ids = sorted(i for i in detected if 0 <= i < 24)
    world = [
        (*cal.to_world(x, y), cal.sheet_z) for i in ids for x, y in marker_corners(i)
    ]
    pixels = np.concatenate([detected[i] for i in ids]) if ids else np.empty((0, 2))
    return np.array(world, float).reshape(-1, 3), pixels.astype(float)


def fit_pose(
    frame: np.ndarray, camera: CameraSetup, cal: Calibration
) -> tuple[CameraSetup, float]:
    """The camera with its pose fitted to the sheet markers in frame, and the mean marker error in pixels."""
    world, pixels = sheet_points(detect_markers(frame), cal)
    if len(world) < 8:
        raise ValueError("fewer than two sheet markers in view")
    k, dist = lens_matrix(camera.intrinsics), np.array(camera.intrinsics.distortion)
    ok, rvec, tvec = cv2.solvePnP(world, pixels, k, dist)
    if not ok:
        raise ValueError("solvePnP found no pose")
    projected, _ = cv2.projectPoints(world, rvec, tvec, k, dist)
    error = float(np.linalg.norm(projected.reshape(-1, 2) - pixels, axis=1).mean())
    r, _ = cv2.Rodrigues(rvec)
    position = (-r.T @ tvec).ravel()
    pose = pose_from_axes(tuple(position), tuple(r[0]), tuple(r[2]), cal.plate_z)
    return replace(camera, pose=pose), error


def fit_lens(
    frames: list[np.ndarray], camera: CameraSetup
) -> tuple[CameraSetup, float]:
    """The camera with its lens fitted to pictures of the sheet from different angles, and the RMS error in pixels."""
    objects, images = [], []
    for frame in frames:
        detected = {i: c for i, c in detect_markers(frame).items() if 0 <= i < 24}
        if len(detected) >= 4:
            ids = sorted(detected)
            objects.append(
                np.array(
                    [(x, y, 0.0) for i in ids for x, y in marker_corners(i)], np.float32
                )
            )
            images.append(np.concatenate([detected[i] for i in ids]).astype(np.float32))
    if len(objects) < 3:
        raise ValueError(
            f"only {len(objects)} pictures show four or more sheet markers; three are needed"
        )
    rms, k, dist, _, _ = cv2.calibrateCamera(
        objects,
        images,
        (camera.width, camera.height),
        lens_matrix(camera.intrinsics),
        np.zeros(5),
        flags=cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3,
    )
    lens = Intrinsics(
        float(k[0, 0]),
        float(k[1, 1]),
        float(k[0, 2]),
        float(k[1, 2]),
        tuple(float(v) for v in dist.ravel()[:5]),
    )
    return replace(camera, intrinsics=lens), float(rms)
