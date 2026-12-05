"""Report a fixed paired evaluation without loading policies or running a task."""

import argparse
from pathlib import Path

from robot_loop.adapters.paired_report import show


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--read", type=Path, required=True, help="saved paired evidence"
    )
    parser.add_argument(
        "--expect-manifest", help="independently recorded manifest SHA-256"
    )
    args = parser.parse_args()
    show(args.read, args.expect_manifest)


if __name__ == "__main__":
    main()
