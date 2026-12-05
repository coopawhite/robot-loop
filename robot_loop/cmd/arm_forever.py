"""Keeps the real arm in forever mode with no one at the laptop: updates the code from origin/main, runs the newest
table policy for a few stack runs, and repeats until runs/robot/STOP exists or a run stops early.

python -m robot_loop.cmd.arm_forever [--runs 5] [--policy policies/v0.json] [--cameras 0,1] [--suite test|learn]
"""

import argparse
import subprocess
import sys
from datetime import UTC, datetime
from pathlib import Path

from robot_loop.adapters import local

OUT = Path("runs/robot")
STOP = OUT / "STOP"
LOG = OUT / "forever.log"


def log(line: str) -> None:
    line = f"{datetime.now(UTC):%Y-%m-%dT%H:%M:%SZ} {line}"
    print(line, flush=True)
    LOG.parent.mkdir(parents=True, exist_ok=True)
    with LOG.open("a") as f:
        f.write(line + "\n")


def git(*args: str) -> subprocess.CompletedProcess:
    return subprocess.run(["git", *args], check=False, capture_output=True, text=True)


def update() -> str:
    """Puts local commits on top of origin/main, or keeps the current code when that fails; the commit it runs."""
    fetched = git("fetch", "origin")
    if fetched.returncode != 0:
        log(f"git fetch failed, running the current code: {fetched.stderr.strip()}")
    elif (rebased := git("rebase", "origin/main")).returncode != 0:
        git("rebase", "--abort")
        log(f"git rebase onto origin/main failed, running the current code: {rebased.stderr.strip() or rebased.stdout.strip()}")
    return git("rev-parse", "--short", "HEAD").stdout.strip()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=5, help="stack runs per restart")
    ap.add_argument("--address", default="192.168.1.10")
    ap.add_argument("--calibration", default="calibration/robot.json")
    ap.add_argument("--cameras", default="0,1")
    ap.add_argument("--suite", default="test", choices=["test", "learn"])
    ap.add_argument("--policy", type=Path, help="run this policy every time, instead of the newest table policy")
    a = ap.parse_args()
    while not STOP.exists():
        commit = update()
        policy = a.policy or local.latest_policy(Path("policies"))
        log(f"restart at {commit} with {policy.as_posix()} for {a.runs} stack runs")
        code = subprocess.run(
            [sys.executable, "-m", "robot_loop.cmd.run_robot", "--policy", str(policy), "--suite", a.suite,
             "--task", "stack", "--forever", "--n", str(a.runs), "--address", a.address,
             "--calibration", a.calibration, "--cameras", a.cameras],
            check=False, stdin=subprocess.DEVNULL,
        ).returncode
        if code:
            log(f"run_robot stopped early (exit {code}); arm_forever stops")
            return
    log(f"{STOP} exists; arm_forever stops")


if __name__ == "__main__":
    main()
