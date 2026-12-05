"""Runs a policy version on the arm and publishes every attempt.

uv run python -m robot_loop.cmd.run_robot --policy policies/v0.json --suite test --cameras 0,1 [--auto | --forever]
    [--task place|stack|unstack]
The default address is the pretend controller; the operator passes the real controller's address.
It exits with 1 when a camera is lost or --forever stops early, so arm_forever stops too.
"""

import argparse
import json
import random
import time
from contextlib import ExitStack
from datetime import UTC, datetime
from pathlib import Path
from uuid import uuid4

from robot_loop.adapters import block_file, local
from robot_loop.adapters.robot import calibration, vision
from robot_loop.adapters.robot.body import CAMERA_NAMES, Camera, RobotBody
from robot_loop.application.attempt import CameraLost
from robot_loop.application.publish import Behind, Fanout
from robot_loop.application.robot_run import (
    Steady,
    run,
    run_auto,
    run_stack,
    run_stack_auto,
    run_stack_forever,
)
from robot_loop.cmd import wiring
from robot_loop.domain import reset, stack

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
    ap.add_argument("--forever", action="store_true",
                    help="with --task stack, reset the cell from whatever is there and run stack runs, asking nothing,"
                    " for --n stack runs or until the STOP file")
    a = ap.parse_args()
    if a.forever and a.task != "stack":
        ap.error("--forever runs only with --task stack")

    cal_path = a.calibration or (Path("calibration/fake.json") if a.address.startswith(LOOPBACK) else None)
    if cal_path is None:
        ap.error("--calibration is required for a real controller")
    cal = calibration.load(cal_path)
    default_n, explore_mm = SUITES[a.suite]
    body = RobotBody(a.address, cal, [Camera(s, n) for s, n in zip([s for s in a.cameras.split(",") if s], CAMERA_NAMES)], a.out / "images")
    with ExitStack() as uploads, ExitStack() as exits:
        exits.callback(body.close)
        policy, source, rng = local.load_policy(a.policy), source_for(a.address), random.Random(a.seed)
        interrupted = a.out / "interrupted.jsonl"

        def audit(record):
            interrupted.parent.mkdir(parents=True, exist_ok=True)
            with interrupted.open("a") as f:
                f.write(json.dumps(record) + "\n")
            print(f"  The moves made before the camera was lost are in {interrupted}.")

        body = Steady(body, input, print, a.auto or a.forever, time.sleep, audit)
        kept = []

        def keep(ep):
            kept.append(ep)
            local.append_rows(a.out / f"{datetime.now(UTC):%Y-%m-%d}.jsonl", [ep])

        telemetry = local.Folder(a.out / "telemetry")
        remote = remote_sink()
        sink = None
        if remote is not None:
            sink = Behind(Fanout((remote, telemetry)), telemetry)
            exits.callback(sink.close)
        sinks = (sink, telemetry)
        uploads.callback(wiring.finish_run, telemetry, kept, remote)
        batch_id = f"robot-{datetime.now(UTC):%Y%m%d-%H%M%S}-{uuid4().hex[:8]}"
        stop = a.out / "STOP"

        def log_stop(reason: str) -> None:
            record = {"time": datetime.now(UTC).isoformat(), "batch_id": batch_id, "task": a.task, "policy": str(a.policy),
                      "auto": a.auto, "reason": reason}
            a.out.mkdir(parents=True, exist_ok=True)
            with (a.out / "stops.jsonl").open("a") as f:
                f.write(json.dumps(record) + "\n")

        if a.task != "place" and cal.stack is None:
            ap.error(f"{cal_path} has no stack spot")
        failed = False
        try:
            if a.task == "place":
                args = (body, policy, cal.targets, a.n or default_n, explore_mm, source, rng, keep, *sinks)
                if a.auto:
                    print(f"Create {stop} to stop after the current attempt.")
                    run_auto(*args, batch_id=batch_id, stopped=stop.exists)
                else:
                    run(*args, batch_id=batch_id)
            else:
                tower = stack.Tower(
                    stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park,
                    tuple(tuple(map(float, c)) for c in vision.sheet_corners(cal)),
                )
                if a.forever:
                    print(f"Create {stop} to stop after the current reset and stack run.")
                    lim = cal.limits
                    area = reset.Area(tower.sheet, lim.x, (lim.y[0], min(lim.y[1], reset.PLACE_MAX_Y_MM)))
                    _, why = run_stack_forever(body, policy, tower, area, a.n, explore_mm, source, rng, keep, *sinks,
                                               batch_id=batch_id, stopped=stop.exists, sleep=time.sleep)
                    if why:
                        print(f"\nStopped: {why}.")
                        log_stop(why)
                        failed = True
                elif a.auto:
                    print(f"Create {stop} to stop after the current stack and unstack cycle.")
                    run_stack_auto(body, policy, tower, a.n or 1, explore_mm, source, rng, keep, *sinks,
                                   batch_id=batch_id, stopped=stop.exists, log_stop=log_stop)
                else:
                    placed = stack.ORDER if a.task == "unstack" else ()
                    run_stack(body, policy, tower, a.task, placed, explore_mm, source, rng, keep, *sinks, batch_id=batch_id,
                              log_stop=log_stop)
        except CameraLost as e:
            failed = True
            log_stop(f"camera lost: {e}")
            if e.moved:
                print(f"\nStopped: {e}. The arm moved during this step, which is left unjudged. The cup may still hold a brick;"
                      " run CUP_OFF.bat in the arm kit to release it.")
            else:
                print(f"\nStopped: {e}. The arm didn't move after the cameras last looked.")
        print(f"\n{sum(ep.reward for ep in kept)} of {len(kept)} {'attempts' if a.task == 'place' else 'steps'} placed.")
        if any(ep.task == "stack" for ep in kept):
            print(f"{stack.stack_rate(kept, len(stack.ORDER)):.0%} of stack runs built the tower.")
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
