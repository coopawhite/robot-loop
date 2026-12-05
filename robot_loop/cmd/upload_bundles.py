"""Uploads the bundles saved in a local folder to R2, and publishes complete runs to Alloy when configured.
A bundle whose manifest R2 already holds is skipped, so the same folder can be uploaded again.

uv run python -m robot_loop.cmd.upload_bundles runs/robot/telemetry
"""

import argparse
from pathlib import Path

from robot_loop.adapters.local import Folder, bundle_files, upload
from robot_loop.cmd import wiring


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", help="folder holding raw/<source>/<date>/<id>/ bundles")
    root = Path(ap.parse_args().root)
    r2 = wiring.r2()
    done = set(r2.keys("raw/", "manifest.json"))
    sent, failed = upload(root, r2, done)
    skipped = len(bundle_files(root)) - sent - failed
    print(f"uploaded {sent} bundles from {root}, {skipped} already in R2, {failed} failed")
    if not failed:
        _, failed = wiring.publish_alloy(Folder(root))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
