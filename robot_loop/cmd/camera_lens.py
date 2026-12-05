"""Fits a camera's lens to pictures of the A3 sheet tilted 30 to 45 degrees each way, and writes it to the camera's file.

uv run python -m robot_loop.cmd.camera_lens --camera cam_a [--images a.jpg b.jpg ...]
Without --images it takes a live frame each time Enter is pressed, until q.
"""

import argparse

import cv2

from robot_loop.adapters.robot import cameras
from robot_loop.adapters.robot.body import Camera


def live_frames(device: int) -> list:
    cam, frames = Camera(str(device)), []
    while (
        input(
            f"{len(frames)} pictures. Tilt the sheet, flat on a board, 30 to 45 degrees a new way and press Enter, or q to finish: "
        ).strip()
        != "q"
    ):
        frame = cam.read()
        if frame is not None:
            frames.append(frame)
    return frames


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", required=True, help="the camera's name, such as cam_a")
    ap.add_argument(
        "--images",
        nargs="*",
        help="ten or so pictures of the sheet, each tilted 30 to 45 degrees a different way",
    )
    a = ap.parse_args()
    path = cameras.path_for(a.camera)
    setup = cameras.load(path)
    frames = (
        [cv2.imread(p) for p in a.images] if a.images else live_frames(setup.device)
    )
    fitted, rms = cameras.fit_lens([f for f in frames if f is not None], setup)
    cameras.save(fitted, path)
    i = fitted.intrinsics
    print(
        f"fx {i.fx:.1f} fy {i.fy:.1f} cx {i.cx:.1f} cy {i.cy:.1f}, RMS error {rms:.2f} px. Wrote {path}."
    )
    print(
        "Fit the pose again with robot_loop.cmd.camera_pose, since it depends on the lens."
    )


if __name__ == "__main__":
    main()
