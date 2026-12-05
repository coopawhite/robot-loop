"""Checks the measured cell in MuJoCo: the URDF poses, then a square of TOUCH moves.

uv run python -m robot_loop.cmd.run_mujoco [--view] [--stack]
"""

import argparse
import json
from pathlib import Path

import numpy as np

from robot_loop.adapters.isaac.touch import SHEET_Z, lip_world
from robot_loop.adapters.mujoco.body import MuJoCoBody
from robot_loop.adapters.mujoco.cell import Cell

POSES = Path("sim/expected_poses.json")
SQUARE = [
    (-240.0, 420.0),
    (-140.0, 420.0),
    (-140.0, 520.0),
    (-240.0, 520.0),
    (-240.0, 420.0),
]


def pose_report(cell: Cell) -> list[dict]:
    report = []
    for pose in json.loads(POSES.read_text())["poses"]:
        target = np.array(pose["joints"], dtype=float)
        cell.set_targets(target)
        for _ in range(360):
            cell.step()
        report.append(
            {
                "joint_error_rad": float(np.abs(cell.joints() - target).max()),
                "flange_error_mm": float(
                    np.linalg.norm(cell.frame_m("flange") - pose["flange"]) * 1000
                ),
                "cup_error_mm": float(
                    np.linalg.norm(cell.frame_m("cup_tip") - pose["cup_tip"]) * 1000
                ),
            }
        )
    return report


def tower_errors(body: MuJoCoBody) -> dict:
    """Height, drift and tilt after a D7 on a D7 with a D2 on top, and a D2 beside it, settle."""
    tall = body.cell.kinds["khaki_tall_2x4_1"].height
    laid = {
        "khaki_tall_2x4_1": (-250.0, 420.0, SHEET_Z),
        "khaki_tall_2x4_2": (-250.0, 420.0, SHEET_Z + tall),
        "yellow_2x4_1": (-250.0, 420.0, SHEET_Z + 2 * tall),
        "yellow_2x4_2": (-100.0, 520.0, SHEET_Z),
    }
    for name, (x, y, z) in laid.items():
        body.place(name, x, y, z + 1.0, 0.0)
    body.settle(240)
    report = {}
    for name, (x, y, z) in laid.items():
        bottom, _, tilt = body.pose(name)
        report[name] = {
            "drift_mm": float(np.linalg.norm(bottom[:2] - (x, y))),
            "height_error_mm": float(bottom[2] - z),
            "tilt_deg": float(tilt),
        }
    return report


def stack_attempt(speed: float) -> int:
    """One stack run through the same loop as the arm. Returns 0 when the tower is built."""
    import random

    from robot_loop.adapters import block_file
    from robot_loop.adapters.robot import calibration
    from robot_loop.application.stack_run import stack_run
    from robot_loop.domain import stack
    from robot_loop.domain.policy import Policy

    body = MuJoCoBody(speed=speed)
    cal = calibration.load("calibration/robot.json")
    tower = stack.Tower(
        stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park
    )
    rng = random.Random(0)
    body.scatter(tower.free, rng)
    steps, placed, why = stack_run(
        body,
        Policy(version=0),
        tower,
        "stack",
        (),
        "mujoco",
        lambda t: None,
        rng,
        truth=body.truth,
    )
    print("tower built" if placed == stack.ORDER else f"stopped: {why}")
    return 0 if placed == stack.ORDER else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--view",
        action="store_true",
        help="open the MuJoCo viewer on the finished pose",
    )
    ap.add_argument("--speed", type=float, default=5.0)
    ap.add_argument(
        "--stack",
        action="store_true",
        help="build one tower from the free spots in calibration/robot.json with policy v0",
    )
    a = ap.parse_args()
    if a.stack:
        raise SystemExit(stack_attempt(a.speed))

    cell = Cell()
    failed = False
    for i, row in enumerate(pose_report(cell)):
        ok = (
            row["joint_error_rad"] < 0.01
            and row["flange_error_mm"] < 1
            and row["cup_error_mm"] < 1
        )
        failed |= not ok
        print(
            f"pose {i}  joint {row['joint_error_rad']:.5f} rad  "
            f"flange {row['flange_error_mm']:.3f} mm  cup {row['cup_error_mm']:.3f} mm"
        )
    plate_z = float(cell.frame_m("plate")[2] * 1000)
    plate_ok = abs(plate_z + 330) < 1
    failed |= not plate_ok
    print(f"plate top  WORLD Z {plate_z:.2f} mm")

    body = MuJoCoBody(cell, speed=a.speed)
    start = SQUARE[0]
    answers = [body.move(*start, 100.0, 0, 0)]
    before = body.cup_tip_mm()
    answers += [body.move(x, y, 100.0, 0, 0) for x, y in SQUARE[1:]]
    drift = float(np.linalg.norm(body.cup_tip_mm() - before))
    error = float(np.linalg.norm(body.cup_tip_mm() - lip_world(*start, 100.0)))
    outside = body.move(200.0, 420.0, 100.0, 0, 0)
    unreachable = body.move(-505.0, 695.0, 300.0, 0, 0)
    square_ok = all(x == "arrived" for x in answers) and drift < 1 and error < 1
    failed |= not square_ok or outside != "rejected" or unreachable != "timeout"
    print(
        f"square  {drift:.3f} mm drift  {error:.3f} mm from target  "
        f"outside {outside}  unreachable {unreachable}"
    )

    tower = MuJoCoBody(speed=a.speed)
    for name, row in tower_errors(tower).items():
        ok = (
            row["drift_mm"] < 1
            and abs(row["height_error_mm"]) < 1
            and row["tilt_deg"] < 2
        )
        failed |= not ok
        print(
            f"brick {name}  drift {row['drift_mm']:.2f} mm  "
            f"height {row['height_error_mm']:.2f} mm  tilt {row['tilt_deg']:.2f} deg"
        )
    if a.view:
        import mujoco.viewer

        mujoco.viewer.launch(cell.model, cell.data)
    raise SystemExit(1 if failed else 0)


if __name__ == "__main__":
    main()
