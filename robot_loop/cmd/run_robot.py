"""Runs a policy version on the arm and publishes every attempt.

uv run --env-file .env python -m robot_loop.cmd.run_robot --policy policies/v0.json --suite test --cameras 0,1 [--auto]
The default address is the pretend controller; the operator passes the real controller's address.
"""

import argparse
import random
from datetime import UTC, datetime
from pathlib import Path

from robot_loop.adapters import local
from robot_loop.adapters.robot import calibration
from robot_loop.adapters.robot.body import Camera, RobotBody
from robot_loop.application.robot_run import run, run_auto
from robot_loop.cmd import wiring

SUITES = {"test": (10, 0.0), "learn": (20, 10.0)}  # attempts and exploration in mm
LOOPBACK = ("127.", "localhost")


def source_for(address: str) -> str:
    return "fake" if address.startswith(LOOPBACK) else "robot"


def remote_sink():
    try:
        return wiring.remote()
    except Exception as e:  # noqa: BLE001 - missing keys or a missing package both mean no upload
        print(f"No R2 upload ({type(e).__name__}); attempts are saved locally.")
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True, type=Path)
    ap.add_argument("--suite", required=True, choices=SUITES)
    ap.add_argument("--n", type=int)
    ap.add_argument("--address", default="127.0.0.1:8080")
    ap.add_argument("--calibration", type=Path)
    ap.add_argument("--cameras", default="0", help="up to three webcam numbers or image files, separated by commas")
    ap.add_argument("--out", type=Path, default=Path("runs/robot"))
    ap.add_argument("--seed", type=int)
    ap.add_argument("--auto", action="store_true", help="run unattended after one start, resetting itself")
    a = ap.parse_args()

    cal_path = a.calibration or (Path("calibration/fake.json") if a.address.startswith(LOOPBACK) else None)
    if cal_path is None:
        ap.error("--calibration is required for a real controller")
    cal = calibration.load(cal_path)
    default_n, explore_mm = SUITES[a.suite]
    body = RobotBody(a.address, cal, [Camera(s) for s in a.cameras.split(",") if s][:3], a.out / "images")
    args = (
        body,
        local.load_policy(a.policy),
        cal.targets,
        a.n or default_n,
        explore_mm,
        source_for(a.address),
        random.Random(a.seed),
        lambda ep: local.append_rows(a.out / f"{datetime.now(UTC):%Y-%m-%d}.jsonl", [ep]),
        remote_sink(),
        local.Folder(a.out / "telemetry"),
    )
    batch_id = f"robot-{datetime.now(UTC):%Y%m%d-%H%M%S}"
    if a.auto:
        stop = a.out / "STOP"
        print(f"Create {stop} to stop after the current attempt.")
        done = run_auto(*args, batch_id=batch_id, stopped=stop.exists)
    else:
        done = run(*args, batch_id=batch_id)
    print(f"\n{sum(ep.reward for ep in done)} of {len(done)} attempts placed.")


if __name__ == "__main__":
    main()
