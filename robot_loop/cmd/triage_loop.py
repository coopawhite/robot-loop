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

from robot_loop.adapters import antioch, github
from robot_loop.cmd import triage as triage_cmd
from robot_loop.cmd import wiring
from robot_loop.cmd.sync_sim import sync_all
from robot_loop.domain import triage_loop

ROBOT = "raw/robot/"
ABANDON = 3  # failed A/Bs of one proposal before the loop gives up on it
SETTLE_S = 60  # the pipeline Worker turns new bundles into table rows within about this long


def load(path: Path, since: str) -> dict:
    """The checkpoint: runs and bundles seen, and the work still owed: runs to publish, a diagnosis, a proposal's A/B."""
    state = json.loads(path.read_text()) if path.exists() else {"since": since, "seen": [], "robot": None, "pending": []}
    return {"unsynced": [], "due": False, "proposal": None, "failures": 0, **state}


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


def acquire(session: dict, idle_timeout: str) -> None:
    """Fills session with one for the A/Bs: a new one the loop owns, or the login's ready one when it is full."""
    try:
        session.update(id=antioch.new_session(idle_timeout), owned=True)
        print(f"started session {session['id']}")
    except subprocess.CalledProcessError:
        ready = triage_loop.ready_session(antioch.sessions())
        if ready is None:
            raise
        session.update(id=ready, owned=False)
        print(f"no session free to start; queueing on {ready}")


def ab_owed(a, state: dict, session: dict) -> None:
    """A/B tests the owed proposal, unless its log already ends in a pull request, comment or abandonment, then clears
    it. After ABANDON failed tries it logs the proposal as abandoned first, then says so on #104; a failed notice is
    retried alone."""
    path = Path(state["proposal"])
    if not triage_loop.acted(json.loads(path.read_text())):
        try:
            if session["id"] is None or not antioch.alive(session["id"]):
                acquire(session, a.idle_timeout)
            triage_cmd.main(["--proposal", str(path), "--antioch-session", session["id"], "--out", a.out, "--gate"])
        except Exception as e:
            state["failures"] += 1
            save(a.checkpoint, state)
            if state["failures"] < ABANDON:
                raise
            save(path, {**json.loads(path.read_text()), "abandoned": repr(e)})
            print(f"abandoned {path} after {ABANDON} failed A/Bs: {e!r}")
    log = json.loads(path.read_text())
    if log.get("abandoned") and not log.get("abandon_notice"):
        log["abandon_notice"] = github.comment(
            104, f"A/B for `{path}` failed {ABANDON} times: {log['abandoned']}; moving on")
        save(path, log)
    state["proposal"], state["failures"] = None, 0
    save(a.checkpoint, state)


def work(a, state: dict, session: dict) -> None:
    """Does the owed stages in order, saving after each one succeeds, so a failed stage is retried on the next look.

    An owed A/B runs before any new diagnosis, so a newer proposal never takes the place of one still untested."""
    if state["unsynced"]:
        state["unsynced"] = sync_all(state["unsynced"])
        save(a.checkpoint, state)
        if state["unsynced"]:
            print(f"{len(state['unsynced'])} runs failed to publish; the diagnosis waits for their retry")
            return
        sleep(SETTLE_S)
    if state["proposal"]:
        ab_owed(a, state, session)
    if state["due"]:
        logs = Path(a.out)
        before = set(logs.glob("*T*Z.json"))
        triage_cmd.main(["--from", a.kind, "--out", a.out])
        new = sorted(set(logs.glob("*T*Z.json")) - before)
        if new and "candidate" in json.loads(new[-1].read_text()):
            state["proposal"] = str(new[-1])
        state["due"] = False
        save(a.checkpoint, state)
        if state["proposal"]:
            ab_owed(a, state, session)


def step(a, state: dict, session: dict) -> None:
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
        if sims or robot or state["unsynced"] or state["due"] or state["proposal"]:
            print(f"would publish {len(sims) + len(state['unsynced'])} runs and run one triage round with the A/B, "
                  "gate and PR or comment")
        return
    state["seen"] += list(found)
    state["unsynced"] += sims
    state["due"] = state["due"] or bool(sims) or robot
    state["pending"] = sorted(pending)
    if robot:
        state["robot"], state["pending"] = keys, []
    save(a.checkpoint, state)
    try:
        work(a, state, session)
    except Exception as e:  # noqa: BLE001 - one bad round must not stop the watcher; its stage is retried
        print(f"round failed: {e!r}")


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
    session = {"id": None, "owned": False}
    try:
        while True:
            step(a, state, session)
            if a.once:
                return 0
            sleep(a.every)
    finally:
        if session["owned"]:
            antioch.release(session["id"])
            print(f"released session {session['id']}")


if __name__ == "__main__":
    raise SystemExit(main())
