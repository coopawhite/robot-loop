"""Runs one read-only SQL query against the robot tables and prints the rows.

    uv run python -m robot_loop.cmd.query "SELECT outcome, count(*) AS n FROM robot.episodes GROUP BY outcome"
    uv run python -m robot_loop.cmd.query --json "SELECT * FROM robot.reviews LIMIT 5"
"""

import argparse
import json

from robot_loop.adapters.basin import BasinReader
from robot_loop.cmd import wiring
from robot_loop.domain.reliability import wilson


def table(rows: list[dict]) -> str:
    if not rows:
        return "(no rows)"
    cols = list(rows[0])
    cells = [[str(r.get(c, "")) for c in cols] for r in rows]
    widths = [max(len(c), *(len(row[i]) for row in cells)) for i, c in enumerate(cols)]
    line = lambda vals: "  ".join(v.ljust(w) for v, w in zip(vals, widths))
    return "\n".join([line(cols), line(["-" * w for w in widths]), *(line(r) for r in cells)])


def with_rate_intervals(rows: list[dict]) -> list[dict]:
    """Add a Wilson interval to SQL rows with integer successes and n."""
    result = []
    for row in rows:
        k, n = row.get("successes"), row.get("n")
        if type(k) is not int or type(n) is not int or not 0 <= k <= n:
            raise ValueError("--rate requires integer successes and n columns with 0 <= successes <= n")
        lo, hi = wilson(k, n)
        result.append({**row, "rate": k / n if n else None, "wilson_95_low": lo, "wilson_95_high": hi})
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sql")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--rate", action="store_true", help="append a rate and 95% Wilson bounds from successes and n")
    a = ap.parse_args()
    wiring.load_env()
    rows = BasinReader().query(a.sql)
    if a.rate:
        try:
            rows = with_rate_intervals(rows)
        except ValueError as error:
            ap.error(str(error))
    print(json.dumps(rows, indent=2, default=str) if a.json else table(rows))


if __name__ == "__main__":
    main()
