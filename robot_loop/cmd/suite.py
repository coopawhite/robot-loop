"""Runs a policy through every regression-suite cell on one Antioch session, appends the results to the suite table,
publishes the training-bank runs and prints the promotion gate against the incumbent.

uv run python -m robot_loop.cmd.suite POLICY [--antioch-session ID] [--seeds 7,12,13] [--n 10] [--incumbent N]
"""

import argparse
import json
import shlex
from pathlib import Path

from robot_loop.adapters import antioch, local
from robot_loop.cmd.sync_sim import sync_all
from robot_loop.domain import suite

TABLE = Path("docs/suite.md")


def read(table: Path) -> list[suite.Result]:
    return suite.parse(table.read_text()) if table.exists() else []


def append(table: Path, results: list[suite.Result]) -> None:
    text = table.read_text() if table.exists() else f"# Regression suite\n\n{suite.HEADER}\n"
    table.write_text(text.rstrip("\n") + "\n" + "".join(suite.table_row(r) + "\n" for r in results))


def verdict(table: Path, version: int, incumbent: int, cells: list[suite.Cell]) -> bool:
    results = read(table)
    verdicts = suite.gate(suite.pooled(results, version), suite.pooled(results, incumbent), cells)
    for cell, v in verdicts.items():
        print(f"  {cell}: {v}")
    ok = suite.promote(verdicts)
    print(f"v{version} against v{incumbent}: {'promote' if ok else 'do not promote'}"
          + (f" ({suite.INCOMPLETE}: v{incumbent} lacks cells)" if suite.INCOMPLETE in verdicts.values() else ""))
    return ok


def command(policy: Path, session: str, cells: list[suite.Cell], n: int, timeout: str) -> list[str]:
    text = str(policy) if local.is_network(policy) else policy.read_text()
    return antioch.rows_command(session, [suite.row(c, text, n) for c in cells], timeout)


def run(policy: Path, session: str, cells: list[suite.Cell], n: int, timeout: str, table: Path) -> list[suite.Result]:
    """Runs the cells, appends the complete runs to the table, publishes the training-bank ones and returns them."""
    version = json.loads(policy.read_text())["version"]
    ids = antioch.run_all(command(policy, session, cells, n, timeout))
    print(f"submitted {len(ids)} runs for {len(cells)} cells")
    done = []
    for run_id in ids:
        rec = antioch.record(run_id)
        results = rec.get("results") or {}
        r = suite.result(version, suite.cell_from_params(rec["params"]), run_id, results)
        ok = suite.complete(rec.get("outcome"), results, n)
        print(f"{rec.get('outcome')}: {suite.table_row(r)}" + ("" if ok else " (incomplete, left out)"))
        if ok:
            done.append(r)
    append(table, done)
    sync_all(r.run_id for r in done if not suite.cell_of(r.cell).regression)
    return done


def gate(base: Path, candidate: Path, session: str, n: int = suite.N, timeout: str = "20m", table: Path = TABLE) -> bool:
    """Runs the suite on the candidate, first backfilling the base's cells the table lacks, and gates the candidate's
    fresh runs against the base's newest run in every cell; a cell either side lacks fails the gate."""
    version = local.load_policy(base).version
    cells = suite.cells(suite.SEEDS)
    if lacking := suite.missing(suite.pooled(read(table), version), cells):
        run(base, session, lacking, n, timeout, table)
    fresh = run(candidate, session, cells, n, timeout, table)
    verdicts = suite.gate(suite.pooled(fresh, json.loads(candidate.read_text())["version"]),
                          suite.pooled(read(table), version), cells)
    for cell, v in verdicts.items():
        print(f"  {cell}: {v}")
    if suite.INCOMPLETE in verdicts.values():
        print(f"gate {suite.INCOMPLETE}: v{version} still lacks cells, so the gate abstains")
    return suite.promote(verdicts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("policy", type=Path, help="a policy file; a table policy is sent as JSON, a network by its synced path")
    ap.add_argument("--antioch-session", help="a warm session to run on; without it, print the command and the gate")
    ap.add_argument("--seeds", default=",".join(map(str, suite.SEEDS)))
    ap.add_argument("--n", type=int, default=suite.N, help="stack runs per cell")
    ap.add_argument("--timeout", default="30m", help="per cell")
    ap.add_argument("--incumbent", type=int, help="the version to gate against; by default the newest table policy")
    ap.add_argument("--policies", default="policies")
    ap.add_argument("--table", type=Path, default=TABLE)
    a = ap.parse_args()
    version = json.loads(a.policy.read_text())["version"]
    incumbent = a.incumbent if a.incumbent is not None else local.load_policy(local.latest_policy(a.policies)).version
    cells = suite.cells(tuple(int(s) for s in a.seeds.split(",")))
    if not a.antioch_session:
        print(shlex.join(command(a.policy, "SESSION_ID", cells, a.n, a.timeout)))
    else:
        run(a.policy, a.antioch_session, cells, a.n, a.timeout, a.table)
    if version != incumbent:
        verdict(a.table, version, incumbent, cells)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
