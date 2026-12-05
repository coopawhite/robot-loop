"""Uploads the bundles saved in a local folder to R2, and to Alloy when ALLOY_API_KEY is set, each manifest last.
A bundle whose manifest R2 already holds is skipped, so the same folder can be uploaded again.

uv run python -m robot_loop.cmd.upload_bundles runs/robot/telemetry
"""

import argparse
from pathlib import Path

from robot_loop.adapters.local import bundle_files, upload
from robot_loop.cmd import wiring


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", help="folder holding raw/<source>/<date>/<id>/ bundles")
    root = Path(ap.parse_args().root)
    done = set(wiring.r2().keys("raw/", "manifest.json"))
    sent, failed = upload(root, wiring.remote(), done)
    skipped = len(bundle_files(root)) - sent - failed
    print(f"uploaded {sent} bundles from {root}, {skipped} already in R2, {failed} failed")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
