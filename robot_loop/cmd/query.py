"""Runs one read-only SQL query against the robot tables and prints the rows.

    uv run --env-file .env python -m robot_loop.cmd.query "SELECT outcome, count(*) AS n FROM robot.episodes GROUP BY outcome"
    uv run --env-file .env python -m robot_loop.cmd.query --json "SELECT * FROM robot.reviews LIMIT 5"
"""

import argparse
import json

from robot_loop.adapters.basin import BasinReader


def table(rows: list[dict]) -> str:
    if not rows:
        return "(no rows)"
    cols = list(rows[0])
    cells = [[str(r.get(c, "")) for c in cols] for r in rows]
    widths = [max(len(c), *(len(row[i]) for row in cells)) for i, c in enumerate(cols)]
    line = lambda vals: "  ".join(v.ljust(w) for v, w in zip(vals, widths))
    return "\n".join([line(cols), line(["-" * w for w in widths]), *(line(r) for r in cells)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sql")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    rows = BasinReader().query(a.sql)
    print(json.dumps(rows, indent=2, default=str) if a.json else table(rows))


if __name__ == "__main__":
    main()
