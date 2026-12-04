"""Sends every raw bundle in R2 through the pipeline again by rewriting its manifest in place.

    uv run --env-file .env python -m robot_loop.cmd.replay_raw [--source robot] [--since 2026-12-05]
"""

import argparse

from robot_loop.cmd import wiring


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="")
    ap.add_argument("--since", default="", help="only bundles on or after this date")
    a = ap.parse_args()
    r2 = wiring.r2()
    prefix = f"raw/{a.source}/" if a.source else "raw/"
    keys = [k for k in r2.keys(prefix, "manifest.json") if not a.since or k.split("/")[2] >= a.since]
    for key in keys:
        r2.put(key, r2.get(key), "application/json")
    print(f"replayed {len(keys)} bundles")


if __name__ == "__main__":
    main()
