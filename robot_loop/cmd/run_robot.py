"""Runs a policy version on the arm and publishes every attempt.

uv run --env-file .env python -m robot_loop.cmd.run_robot --policy policies/v0.json --suite test --cameras 0,1 [--auto]
    [--task place|stack|unstack] [--servo auto|on|off]
The default address is the pretend controller; the operator passes the real controller's address.
"""

import argparse
import random
from datetime import UTC, datetime
from pathlib import Path

from robot_loop.adapters import block_file, local
from robot_loop.adapters.robot import calibration, cameras
from robot_loop.adapters.robot.body import CAMERA_NAMES, Camera, RobotBody
from robot_loop.application.robot_run import run, run_auto, run_stack, run_stack_auto
from robot_loop.cmd import wiring
from robot_loop.domain import stack
from robot_loop.domain.servo import Settings

SUITES = {"test": (10, 0.0), "learn": (20, 10.0)}  # attempts and exploration in mm
LOOPBACK = ("127.", "localhost")


def source_for(address: str) -> str:
    return "fake" if address.startswith(LOOPBACK) else "robot"


def remote_sink():
    try:
        return wiring.r2()
    except Exception as e:  # noqa: BLE001 - missing keys or a missing package both mean no upload
        print(f"No R2 upload ({type(e).__name__}); attempts are saved locally.")
        return None


def camera_files(n: int) -> list:
    """The camera file of each webcam in --cameras order, or none at all when one is missing."""
    paths = [cameras.path_for(name) for name in CAMERA_NAMES[:n]]
    return [cameras.load(p) for p in paths] if all(p.exists() for p in paths) else []


def servo_off_because(cal, setups: list) -> str:
    """Why the cameras cannot find the cup, or '' when they can."""
    if cal.tool is None:
        return "the calibration names no tool markers"
    if cal.tool.cup is None:
        return "the cup's offset from the tool markers is not measured"
    return "" if setups else "a webcam has no camera file"


def servo_for(choice: str, cal, setups: list) -> Settings | None:
    """The camera correction settings, or None to run open-loop; auto turns it on when the cup can be seen."""
    if choice == "on" or (choice == "auto" and not servo_off_because(cal, setups)):
        return Settings()
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True, type=Path)
    ap.add_argument("--suite", required=True, choices=SUITES)
    ap.add_argument("--task", choices=["place", "stack", "unstack"], default="place",
                    help="place moves one block per attempt; stack builds the tower; unstack takes a full tower down."
                    " With --auto, stack and unstack both run cycles of a stack run then an unstack run")
    ap.add_argument("--n", type=int, help="attempts with --task place, or stack and unstack cycles with --auto")
    ap.add_argument("--address", default="127.0.0.1:8080")
    ap.add_argument("--calibration", type=Path)
    ap.add_argument("--cameras", default="0", help="up to three webcam numbers or image files, separated by commas")
    ap.add_argument("--out", type=Path, default=Path("runs/robot"))
    ap.add_argument("--seed", type=int)
    ap.add_argument("--auto", action="store_true", help="run unattended after one start, resetting itself")
    ap.add_argument("--servo", choices=["auto", "on", "off"], default="auto",
                    help="correct the cup with the cameras at each hover; auto is on when the calibration names the"
                    " tool markers with a measured cup offset and every webcam has a camera file")
    a = ap.parse_args()

    cal_path = a.calibration or (Path("calibration/fake.json") if a.address.startswith(LOOPBACK) else None)
    if cal_path is None:
        ap.error("--calibration is required for a real controller")
    cal = calibration.load(cal_path)
    default_n, explore_mm = SUITES[a.suite]
    webcams = [Camera(s) for s in a.cameras.split(",") if s][:3]
    setups = camera_files(len(webcams))
    servo = servo_for(a.servo, cal, setups)
    why = servo_off_because(cal, setups)
    print(f"Camera correction {'on' if servo else 'off'}" + (f": {why}." if why else "."))
    body = RobotBody(a.address, cal, webcams, a.out / "images", setups=setups)
    policy, source, rng = local.load_policy(a.policy), source_for(a.address), random.Random(a.seed)
    keep = lambda ep: local.append_rows(a.out / f"{datetime.now(UTC):%Y-%m-%d}.jsonl", [ep])
    sinks = (remote_sink(), local.Folder(a.out / "telemetry"))
    batch_id = f"robot-{datetime.now(UTC):%Y%m%d-%H%M%S}"
    stop = a.out / "STOP"

    if a.task == "place":
        args = (body, policy, cal.targets, a.n or default_n, explore_mm, source, rng, keep, *sinks)
        if a.auto:
            print(f"Create {stop} to stop after the current attempt.")
            done = run_auto(*args, batch_id=batch_id, stopped=stop.exists, servo=servo)
        else:
            done = run(*args, batch_id=batch_id, servo=servo)
        print(f"\n{sum(ep.reward for ep in done)} of {len(done)} attempts placed.")
        return

    if cal.stack is None:
        ap.error(f"{cal_path} has no stack spot")
    tower = stack.Tower(stack.ORDER, cal.stack, cal.targets, block_file.load())
    if a.auto:
        print(f"Create {stop} to stop after the current stack and unstack cycle.")
        done = run_stack_auto(body, policy, tower, a.n or 1, explore_mm, source, rng, keep, *sinks,
                              batch_id=batch_id, stopped=stop.exists, servo=servo)
    else:
        placed = stack.ORDER if a.task == "unstack" else ()
        done = run_stack(body, policy, tower, a.task, placed, explore_mm, source, rng, keep, *sinks, batch_id=batch_id,
                         servo=servo)
    print(f"\n{sum(ep.reward for ep in done)} of {len(done)} steps placed.")
    if any(ep.task == "stack" for ep in done):
        print(f"{stack.stack_rate(done, len(tower.order)):.0%} of stack runs built the tower.")


if __name__ == "__main__":
    main()
