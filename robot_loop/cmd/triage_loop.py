"""Watches the team's finished Antioch runs and the real arm's new bundles, and after each publishes the runs and runs a
triage round: the diagnosis, the top fix's A/B on a session, the suite gate, then a draft PR or #104 comment.

uv run python -m robot_loop.cmd.triage_loop [--every 60] [--since TIME] [--once] [--dry-run]
"""

import argparse
import json
import os
import signal
import subprocess
import sys
from datetime import UTC, datetime
from pathlib import Path
from time import sleep

from robot_loop.adapters import antioch
from robot_loop.cmd import triage as triage_cmd
from robot_loop.cmd import wiring
from robot_loop.cmd.sync_sim import sync_all
from robot_loop.domain import triage_loop

ROBOT = "raw/robot/"
SETTLE_S = 60  # the pipeline Worker turns new bundles into table rows within about this long


def load(path: Path, since: str) -> dict:
    if path.exists():
        return json.loads(path.read_text())
    return {"since": since, "seen": [], "robot": None, "pending": []}


def save(path: Path, state: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(state, indent=1) + "\n")


def look(state: dict) -> tuple[dict[str, str | None], bool, set[str], list[str]]:
    """The new finished runs with why each is skipped, whether the arm's new bundles have settled, and the bundles."""
    since_us = int(datetime.fromisoformat(state["since"]).timestamp() * 1e6)
    runs = [r for s in triage_loop.SCENARIOS for r in antioch.finished(s)]
    found = triage_loop.new_runs(runs, set(state["seen"]), since_us)
    keys = wiring.r2().keys(ROBOT, "manifest.json")
    if state["robot"] is None:
        state["robot"] = keys
    robot, pending = triage_loop.settled(keys, state["robot"], state["pending"])
    return found, robot, pending, keys


def acquire(idle_timeout: str) -> tuple[str, bool]:
    """A session for the A/Bs and whether the loop started it: a new one, or the login's ready one when it is full."""
    try:
        session = antioch.new_session(idle_timeout)
    except subprocess.CalledProcessError:
        session = triage_loop.ready_session(antioch.sessions())
        if session is None:
            raise
        print(f"no session free to start; queueing on {session}")
        return session, False
    print(f"started session {session}")
    return session, True


def round_(a, sims: list[str], session: tuple[str, bool] | None) -> tuple[str, bool] | None:
    """Publishes the runs, asks for a proposal, and A/B tests its fix on a session; returns it and whether it is ours."""
    if sims:
        sync_all(sims)
        sleep(SETTLE_S)
    logs = Path(a.out)
    before = set(logs.glob("*T*Z.json"))
    triage_cmd.main(["--from", a.kind, "--out", a.out])
    new = sorted(set(logs.glob("*T*Z.json")) - before)
    if not new or "candidate" not in json.loads(new[-1].read_text()):
        return session
    if session is None or not antioch.alive(session[0]):
        session = acquire(a.idle_timeout)
    triage_cmd.main(["--proposal", str(new[-1]), "--antioch-session", session[0], "--out", a.out, "--gate"])
    return session


def step(a, state: dict, session: tuple[str, bool] | None) -> tuple[str, bool] | None:
    found, robot, pending, keys = look(state)
    sims = [run_id for run_id, why in found.items() if why is None]
    old = [run_id for run_id, why in found.items() if why == triage_loop.BEFORE]
    if old:
        print(f"{len(old)} runs finished before {state['since']}")
    for run_id, why in found.items():
        if why != triage_loop.BEFORE:
            print(f"run {run_id}: {why or 'new, starts a round'}")
    print(f"real arm: {len(set(keys) - set(state['robot']))} new bundles, " + ("settled, starts a round" if robot
          else "still arriving" if pending else "none"))
    if a.dry_run:
        if sims or robot:
            print(f"would publish {len(sims)} runs and run one triage round with the A/B, gate and PR or comment")
        return session
    state["seen"] += list(found)
    state["pending"] = sorted(pending)
    if robot:
        state["robot"], state["pending"] = keys, []
    save(a.checkpoint, state)
    if sims or robot:
        try:
            session = round_(a, sims, session)
        except Exception as e:  # noqa: BLE001 - one bad round must not stop the watcher
            print(f"round failed: {e!r}")
    return session


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--every", type=float, default=60.0, help="seconds between looks")
    ap.add_argument("--since", help="ISO 8601 time; runs finished before it start no round. By default the first start")
    ap.add_argument("--once", action="store_true", help="look once and exit")
    ap.add_argument("--dry-run", action="store_true", help="print what is new and what would start a round; run nothing")
    ap.add_argument("--from", dest="kind", choices=wiring.READERS, default="basin")
    ap.add_argument("--out", default="runs/triage")
    ap.add_argument("--checkpoint", type=Path, default=Path("runs/loop/checkpoint.json"))
    ap.add_argument("--idle-timeout", default="30m", help="for the session the loop starts for its A/Bs")
    a = ap.parse_args()
    wiring.load_env()
    if not a.dry_run and not os.environ.get("OPENAI_API_KEY"):
        ap.error("the loop needs OPENAI_API_KEY")
    state = load(a.checkpoint, a.since or datetime.now(UTC).isoformat())
    if a.since:
        state["since"] = a.since
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    session = None
    try:
        while True:
            session = step(a, state, session)
            if a.once:
                return 0
            sleep(a.every)
    finally:
        if session and session[1]:
            antioch.release(session[0])
            print(f"released session {session[0]}")


if __name__ == "__main__":
    raise SystemExit(main())
