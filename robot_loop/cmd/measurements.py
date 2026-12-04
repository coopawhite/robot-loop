"""Prints the newest saved version of each measurements section from R2 as JSON.

    uv run python -m robot_loop.cmd.measurements
"""

import json

from robot_loop.cmd.wiring import r2

SECTIONS = ("controller", "sheet", "stack", "cameras", "blocks", "rules", "lighting")


def newest(bucket) -> dict:
    """Keys are measurements/<UTC time>/<section>.json, so the largest key is the newest."""
    out = {}
    for section in SECTIONS:
        keys = bucket.keys("measurements/", f"{section}.json")
        out[section] = json.loads(bucket.get(max(keys))) if keys else None
    return out


def main():
    print(json.dumps(newest(r2()), indent=2))


if __name__ == "__main__":
    main()
