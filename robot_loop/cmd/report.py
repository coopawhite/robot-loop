"""Prints success per source and policy version, then per version the policy kind, towers, placed steps per level, mean
place error and reset steps, and the top causes. Each rate is k/n with its Wilson 95% interval; `--json` prints JSON.

uv run python -m robot_loop.cmd.report [--from basin|r2|local|rows] [--root DIR] [--source robot] [--since TIME] [--chart PATH] [--json]
"""

import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

from robot_loop.adapters import chart, local
from robot_loop.cmd import wiring
from robot_loop.domain import stack
from robot_loop.domain.learn import mean_landing_mm
from robot_loop.domain.triage import rate, wilson


def counts(k: int, n: int) -> dict:
    lo, hi = wilson(k, n)
    return {"k": k, "n": n, "rate": k / n if n else 0.0, "lo": lo, "hi": hi}


def policy_kind(folder: Path, version: int) -> str:
    """`net` for a network policy, `table` for a table policy, and `?` when the folder lacks the version's file."""
    path = folder / f"v{version}.json"
    return ("net" if local.is_network(path) else "table") if path.exists() else "?"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="kind", choices=wiring.READERS, default="basin")
    ap.add_argument("--root", default="outputs/telemetry", help="folder for --from local, or of dated rows files for --from rows")
    ap.add_argument("--since", help="ISO 8601 time; older attempts are ignored")
    ap.add_argument("--source", action="append", default=[], help="only this source's attempts, such as robot; repeatable")
    ap.add_argument("--policies", type=Path, default=Path("policies"), help="the policy files that tell table from net")
    ap.add_argument("--chart", type=Path, help="a PNG file for the stack rate per version and step success per level")
    ap.add_argument("--json", action="store_true", help="print the counts and intervals as JSON instead of tables")
    a = ap.parse_args()
    reader = wiring.open_reader(a.kind, a.root)
    eps = reader.episodes(a.since, tuple(a.source))
    groups = defaultdict(list)
    for ep in eps:
        groups[(ep.source, ep.policy_version)].append(ep)
    stacked, resets = stack.stack_steps(eps), stack.reset_steps(eps)
    versions = sorted(stacked.keys() | resets.keys())
    if a.chart and stacked:
        newest = stack.newest_versions(stacked)
        chart.write(
            a.chart,
            stack.rates_by_version(eps, len(stack.ORDER)),
            {key: stack.level_success(stacked[key]) for key in newest},
        )
    if a.json:
        print(json.dumps({
            "attempts": [
                {"source": source, "version": version, "placed": counts(sum(ep.reward for ep in group), len(group))}
                for (source, version), group in sorted(groups.items())
            ],
            "stack": [
                {"source": source, "version": version, "policy": policy_kind(a.policies, version),
                 "towers": counts(*stack.towers(steps, len(stack.ORDER))),
                 "levels": {lvl: counts(*pt) for lvl, pt in stack.level_success(steps).items()},
                 "place_mm": mean_landing_mm(steps), "resets": resets.get((source, version), 0)}
                for source, version in versions
                for steps in [stacked.get((source, version), [])]
            ],
        }, indent=2))
        return
    print(f"{'source':<6} {'version':>7} {'placed (95% interval)':>22}  causes")
    for (source, version), group in sorted(groups.items()):
        causes = Counter(ep.cause for ep in group if ep.cause)
        placed = rate(sum(ep.reward for ep in group), len(group))
        print(f"{source:<6} {version:>7} {placed:>22}  {dict(causes.most_common(3))}")
    if versions:
        print(
            f"\n{'source':<6} {'version':>7} {'policy':>6} {'towers (95% interval)':>22} {'place mm':>8} {'resets':>6}  "
            "placed steps per level"
        )
        for source, version in versions:
            steps = stacked.get((source, version), [])
            towers = rate(*stack.towers(steps, len(stack.ORDER))) if steps else "-"
            error = mean_landing_mm(steps)
            place_mm = f"{error:.1f}" if error is not None else "-"
            per_level = " ".join(f"L{lvl} {rate(p, t)}" for lvl, (p, t) in stack.level_success(steps).items())
            print(
                f"{source:<6} {version:>7} {policy_kind(a.policies, version):>6} {towers:>22} {place_mm:>8} "
                f"{resets.get((source, version), 0):>6}  {per_level}"
            )
    if a.chart:
        print(f"\nwrote {a.chart}" if stacked else "\nno stack runs to chart")
    ids = {ep.id for ep in eps}
    suggested = Counter(r.suggested_cause for r in reader.reviews(a.since) if r.episode_id in ids)
    if suggested:
        print(f"\nmodel review causes: {dict(suggested.most_common(5))}")

if __name__ == "__main__":
    main()
