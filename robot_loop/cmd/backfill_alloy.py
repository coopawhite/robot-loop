"""Publishes whole runs to Alloy from the attempt bundles in R2.

uv run python -m robot_loop.cmd.backfill_alloy [--source sim] [--since 2026-12-05] [--dry-run]
"""

import argparse

from robot_loop.adapters.alloy import RUNS, SEAL, publish_runs, upload_recording
from robot_loop.cmd import wiring


def backfill(store, upload, source: str, since: str = "") -> tuple[int, int]:
    return publish_runs(store, store.keys(f"{RUNS}{source}/", SEAL), upload, since)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="sim")
    ap.add_argument("--since", default="", help="runs with an attempt on or after this date")
    ap.add_argument(
        "--dry-run", action="store_true", help="build every recording and upload none"
    )
    a = ap.parse_args()
    store = wiring.r2()
    if a.dry_run:
        sent, failed = backfill(store, lambda files, name: None, a.source, a.since)
        print(f"would send {sent} recordings to Alloy, {failed} failed")
    else:
        sent, failed = backfill(store, upload_recording, a.source, a.since)
        print(f"sent {sent} recordings to Alloy, {failed} failed")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
