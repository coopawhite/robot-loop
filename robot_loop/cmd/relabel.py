"""Publishes a new label for an attempt; the newest label per attempt is the true one.

uv run python -m robot_loop.cmd.relabel ID CAUSE --by operator|triage-agent [--outcome OUTCOME] [--note TEXT] [--from basin|r2|local] [--publish local|r2]
"""

import argparse
import sys
from datetime import UTC, datetime

from robot_loop.application.publish import publish_label
from robot_loop.cmd import wiring
from robot_loop.domain.labels import first_label, relabel
from robot_loop.domain.model import CAUSES, OUTCOMES


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("id")
    ap.add_argument("cause", choices=[c for c in CAUSES if c])
    ap.add_argument("--by", required=True, choices=["operator", "triage-agent"])
    ap.add_argument("--outcome", default="", choices=["", *OUTCOMES])
    ap.add_argument("--note", default="")
    ap.add_argument("--from", dest="kind", choices=wiring.READERS, default="basin")
    ap.add_argument("--root", default="outputs/telemetry", help="folder for --from local, or of dated rows files for --from rows")
    ap.add_argument("--publish", choices=["local", "r2"], default="r2")
    a = ap.parse_args()
    found = wiring.open_reader(a.kind, a.root).episodes(episode_id=a.id)
    if not found:
        sys.exit(f"no attempt with id {a.id}")
    ep = found[0]
    new = relabel(first_label(ep), a.by, datetime.now(UTC).isoformat(), a.outcome, a.cause, a.note)
    sink = wiring.remote() if a.publish == "r2" else wiring.local(a.root)
    print(publish_label(sink, ep, new))


if __name__ == "__main__":
    main()
