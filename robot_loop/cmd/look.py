"""Prints the blocks the webcams see, in robot WORLD millimetres, without talking to the controller.

uv run python -m robot_loop.cmd.look --calibration calibration/robot.json --cameras 0,1
"""

import argparse
from pathlib import Path

from robot_loop.adapters.robot import calibration
from robot_loop.adapters.robot.body import Camera, RobotBody


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calibration", type=Path, default=Path("calibration/robot.json"))
    ap.add_argument("--cameras", default="0", help="up to three webcam numbers or image files, separated by commas")
    a = ap.parse_args()
    cameras = [Camera(s) for s in a.cameras.split(",") if s][:3]
    blocks = RobotBody("127.0.0.1:9", calibration.load(a.calibration), cameras, "runs/robot/images").look()
    for b in blocks:
        print(f"{b.colour} {b.kind} at X {b.x:.1f} Y {b.y:.1f} angle {b.angle:.1f}, top {b.top:.1f} mm")
    print(f"{len(blocks)} blocks seen")


if __name__ == "__main__":
    main()
