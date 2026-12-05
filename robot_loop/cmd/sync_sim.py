"""Downloads a batch run's bundles from Antioch, uploads them to R2 with each manifest last, and keeps its episode rows.

uv run python -m robot_loop.cmd.sync_sim RUN_ID
"""

import argparse
from pathlib import Path

from robot_loop.adapters.alloy import seal_archive
from robot_loop.adapters.antioch import download, extract, keep_rows
from robot_loop.adapters.local import Folder, bundle_files, upload
from robot_loop.cmd import wiring


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_id", help="an lrmate_batch scenario run")
    ap.add_argument("--out", default="outputs/sim-sync")
    ap.add_argument("--runs", default="runs/sim")
    ap.add_argument("--require-alloy", action="store_true", help="fail before downloading if Alloy is not configured")
    a = ap.parse_args()
    wiring.load_env()
    if a.require_alloy and not wiring.alloy_enabled():
        ap.error("--require-alloy needs ALLOY_API_KEY")
    folder = Path(a.out) / a.run_id
    unpacked = extract(download(a.run_id, folder), folder / "unpacked")
    r2 = wiring.r2()
    roots = sorted(path for path in unpacked.rglob("telemetry") if path.is_dir() and bundle_files(path))
    if not roots:
        print(f"Run {a.run_id} contains no telemetry folders.")
        return 1
    existing = set(r2.keys("raw/sim/", "manifest.json"))
    sent = failed = 0
    kept = []
    for root in roots:
        ok, errors = upload(root, r2, existing)
        sent += ok
        failed += errors
        kept += keep_rows(root.parent, Path(a.runs) / root.parent.relative_to(unpacked))
        if not errors:
            store = Folder(root)
            seals = seal_archive(store, store.keys("raw/", "manifest.json"))
            _, errors = wiring.publish_alloy(store, r2, seals)
            failed += errors
    print(f"Run {a.run_id}: {sent} attempt bundles uploaded, {failed} failures; rows in {', '.join(map(str, kept))}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
