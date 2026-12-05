"""Fits a camera's pose to the A3 sheet's markers and writes it to the camera's file.

uv run python -m robot_loop.cmd.camera_pose --camera cam_a [--device 0 | --image shot.jpg]
"""

import argparse
import math
from pathlib import Path

import cv2

from robot_loop.adapters.robot import calibration, cameras
from robot_loop.adapters.robot.body import Camera
from robot_loop.domain.camera import Pose, c920

LENS_CHECK_MM = 2.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", required=True, help="the camera's name, such as cam_a")
    ap.add_argument(
        "--device",
        type=int,
        help="the webcam number; needed only for a camera with no file yet",
    )
    ap.add_argument("--image", help="a picture to fit instead of a live frame")
    ap.add_argument("--calibration", type=Path, default=Path("calibration/robot.json"))
    a = ap.parse_args()
    path = cameras.path_for(a.camera)
    if path.exists():
        setup = cameras.load(path)
    elif a.device is not None:
        setup = c920(a.camera, a.device, Pose((0.0, 0.0, 0.0), (0.0, 0.0, -1.0)))
    else:
        raise SystemExit(f"{path} does not exist; pass --device to create it")
    frame = cv2.imread(a.image) if a.image else Camera(str(setup.device)).read()
    if frame is None:
        raise SystemExit("no picture to fit")
    fitted, error_px = cameras.fit_pose(frame, setup, calibration.load(a.calibration))
    cameras.save(fitted, path)
    p = fitted.pose
    error_mm = error_px * math.dist(p.position, p.look_at) / fitted.intrinsics.fx
    print(
        f"{a.camera} at X {p.position[0]:.1f} Y {p.position[1]:.1f} Z {p.position[2]:.1f}, looking at X {p.look_at[0]:.1f} Y {p.look_at[1]:.1f}, roll {p.roll_deg:.1f}"
    )
    print(
        f"Markers are off by {error_px:.2f} px, about {error_mm:.1f} mm on the sheet. Wrote {path}."
    )
    if error_mm > LENS_CHECK_MM:
        print(
            f"That is over {LENS_CHECK_MM} mm, so fit this camera's lens with robot_loop.cmd.camera_lens."
        )


if __name__ == "__main__":
    main()
