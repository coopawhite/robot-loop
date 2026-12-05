"""Prints the bricks the webcams see, in robot WORLD millimetres, without talking to the controller.

uv run python -m robot_loop.cmd.look [--cameras 1,2 or picture files] [--save DIR]
"""

import argparse
from datetime import datetime
from pathlib import Path

import cv2

from robot_loop.adapters import block_file
from robot_loop.adapters.robot import calibration, cameras
from robot_loop.adapters.robot.body import CAMERA_NAMES, Camera
from robot_loop.adapters.robot.vision import make_vision


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calibration", type=Path, default=Path("calibration/robot.json"))
    ap.add_argument(
        "--cameras",
        help="webcam numbers or picture files for cam_a and cam_b, separated by commas; by default the camera files' devices",
    )
    ap.add_argument(
        "--save",
        type=Path,
        help="a folder to write one full-size frame per camera into",
    )
    a = ap.parse_args()

    names = [n for n in CAMERA_NAMES if cameras.path_for(n).exists()]
    setups = [cameras.load(cameras.path_for(n)) for n in names]
    sources = a.cameras.split(",") if a.cameras else [str(s.device) for s in setups]
    feeds = [Camera(s, n) for s, n in zip(sources, names)]
    frames = [f.read() for f in feeds]
    for f in feeds:
        f.close()

    if a.save:
        a.save.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%dT%H%M%S")
        for name, frame in zip(names, frames):
            if frame is not None:
                cv2.imwrite(
                    str(a.save / f"{stamp}_{name}.jpg"),
                    frame,
                    [cv2.IMWRITE_JPEG_QUALITY, 92],
                )

    for name, frame, feed in zip(names, frames, feeds):
        rate = "" if feed.fps is None else f" at {feed.fps:g} fps"
        print(
            f"{name}: {'no picture' if frame is None else f'{frame.shape[1]}x{frame.shape[0]}'}{rate}"
        )
    blocks = make_vision(calibration.load(a.calibration), setups, block_file.load())(
        frames
    )
    for b in blocks:
        print(
            f"{b.kind} ({b.colour}) at X {b.x:.1f} Y {b.y:.1f} angle {b.angle:.1f}, top {b.top:.1f} mm"
        )
    print(f"{len(blocks)} bricks seen")


if __name__ == "__main__":
    main()
