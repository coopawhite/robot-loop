"""Prints the blocks the webcams see, in robot WORLD millimetres, without talking to the controller.

uv run python -m robot_loop.cmd.look --calibration calibration/robot.json --cameras 0,1
"""

import argparse
from pathlib import Path

from robot_loop.adapters import block_file
from robot_loop.adapters.robot import calibration
from robot_loop.adapters.robot.body import Camera, RobotBody
from robot_loop.adapters.robot.vision import tower_levels
from robot_loop.domain.stack import ORDER


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calibration", type=Path, default=Path("calibration/robot.json"))
    ap.add_argument("--cameras", default="0", help="up to three webcam numbers or image files, separated by commas")
    a = ap.parse_args()
    cameras = [Camera(s) for s in a.cameras.split(",") if s][:3]
    blocks = RobotBody("127.0.0.1:9", calibration.load(a.calibration), cameras, "runs/robot/images").look()
    kinds = block_file.load()
    for b in blocks:
        levels = tower_levels(b.top, ORDER, kinds) if b.kind in ORDER else None
        tower = f", {levels} high in the default order" if levels else ""
        print(f"{b.colour} {b.kind} at X {b.x:.1f} Y {b.y:.1f} angle {b.angle:.1f}, top {b.top:.1f} mm{tower}")
    print(f"{len(blocks)} blocks seen")


if __name__ == "__main__":
    main()
