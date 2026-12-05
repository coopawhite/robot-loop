"""Downloads a batch run's bundles from Antioch, uploads them to R2 with each manifest last, and keeps its episode rows.

uv run --env-file .env python -m robot_loop.cmd.sync_sim RUN_ID
"""

import argparse
from pathlib import Path

from robot_loop.adapters.antioch import download, extract, keep_rows
from robot_loop.adapters.local import upload
from robot_loop.cmd import wiring


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_id", help="an lrmate_batch scenario run")
    ap.add_argument("--out", default="outputs/sim-sync")
    ap.add_argument("--runs", default="runs/sim")
    a = ap.parse_args()
    folder = Path(a.out) / a.run_id
    unpacked = extract(download(a.run_id, folder), folder / "unpacked")
    sent, failed = upload(unpacked / "telemetry", wiring.remote())
    kept = keep_rows(unpacked, Path(a.runs))
    print(f"uploaded {sent} bundles from run {a.run_id}, {failed} failed; rows in {', '.join(map(str, kept))}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
