"""Downloads batch or RL evaluation bundles, publishes them and keeps each policy's rows.

uv run python -m robot_loop.cmd.sync_sim RUN_ID [--require-alloy]
"""

import argparse
from pathlib import Path

from robot_loop.adapters.antioch import download, extract, keep_rows, upload_bundles
from robot_loop.cmd import wiring


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_id", help="an lrmate_batch or rl_stack_eval run with bundles.tar.gz")
    ap.add_argument("--require-alloy", action="store_true", help="fail if Alloy is unconfigured or any recording upload fails")
    ap.add_argument("--out", default="outputs/sim-sync")
    ap.add_argument("--runs", default="runs/sim")
    a = ap.parse_args()
    try:
        sink = wiring.remote(require_alloy=a.require_alloy)
    except ValueError as e:
        ap.error(str(e))
    folder = Path(a.out) / a.run_id
    unpacked = extract(download(a.run_id, folder), folder / "unpacked")
    kept = keep_rows(unpacked, Path(a.runs))
    sent, failed = upload_bundles(unpacked, sink)
    destination = "R2 and Alloy" if a.require_alloy else "R2 (Alloy best-effort when configured)"
    print(f"uploaded {sent} bundles to {destination} from run {a.run_id}, {failed} failed; rows in {', '.join(map(str, kept))}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
