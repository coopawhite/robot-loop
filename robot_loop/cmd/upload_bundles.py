"""Uploads telemetry bundles saved in a local folder to R2, each bundle's manifest last.

uv run --env-file .env python -m robot_loop.cmd.upload_bundles runs/robot/telemetry
"""

import argparse
from pathlib import Path

from robot_loop.adapters.local import upload
from robot_loop.cmd import wiring


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", help="folder holding raw/<source>/<date>/<id>/ bundles")
    root = Path(ap.parse_args().root)
    sent, failed = upload(root, wiring.remote())
    print(f"uploaded {sent} bundles from {root}, {failed} failed")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
