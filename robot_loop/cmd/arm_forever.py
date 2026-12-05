"""Keeps the real arm in forever mode with no one at the laptop: updates the code from origin/main, runs the newest table
and network policies in turn for a few stack runs each, and repeats until runs/robot/STOP exists or a run stops early.

python -m robot_loop.cmd.arm_forever [--runs 5] [--policy policies/v0.json] [--cameras 0,1] [--suite test|learn]
"""

import argparse
import re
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


def last_policy(log_path: Path = LOG) -> Path | None:
    """The policy the newest restart in the log ran, or None when the log has no restart."""
    found = re.findall(r" restart at \S+ with (\S+) ", log_path.read_text()) if log_path.exists() else []
    return Path(found[-1]) if found else None


def loads(path: Path) -> bool:
    """Whether the policy loads here; a network policy needs PyTorch and its .pt file."""
    try:
        local.load_policy(path)
    except (ImportError, OSError, RuntimeError) as e:
        log(f"warning: {path.as_posix()} doesn't load ({type(e).__name__}: {e}); running the table policy")
        return False
    return True


def next_policy(folder: Path, last: Path | None) -> Path:
    """The newest network policy after a restart that ran a table policy, and otherwise the newest table policy."""
    table, network = local.latest_policy(folder), local.latest_network(folder)
    after_table = last is not None and last.exists() and not local.is_network(last)
    return network if network and after_table and loads(network) else table


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=5, help="stack runs per restart")
    ap.add_argument("--address", default="192.168.1.10")
    ap.add_argument("--calibration", default="calibration/robot.json")
    ap.add_argument("--cameras", default="0,1")
    ap.add_argument("--suite", default="test", choices=["test", "learn"])
    ap.add_argument("--policy", type=Path, help="run this policy every time, instead of the newest table and network in turn")
    a = ap.parse_args()
    while not STOP.exists():
        commit = update()
        policy = a.policy or next_policy(Path("policies"), last_policy())
        kind = "network" if local.is_network(policy) else "table"
        log(f"restart at {commit} with {policy.as_posix()} ({kind} policy) for {a.runs} stack runs")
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
