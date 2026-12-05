"""Prints success per source and policy version, the stack rate and placed steps per level, and the top causes.

uv run python -m robot_loop.cmd.report [--from basin|r2|local] [--source robot] [--since TIME] [--chart PATH]
"""

import argparse
from collections import Counter, defaultdict
from pathlib import Path

from robot_loop.adapters import chart
from robot_loop.cmd import wiring
from robot_loop.domain import stack
from robot_loop.domain.reliability import rate


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="kind", choices=wiring.READERS, default="basin")
    ap.add_argument("--root", default="outputs/telemetry", help="folder for --from local")
    ap.add_argument("--since", help="ISO 8601 time; older attempts are ignored")
    ap.add_argument("--source", action="append", default=[], help="only this source's attempts, such as robot; repeatable")
    ap.add_argument("--chart", type=Path, help="a PNG file for the stack rate per version and step success per level")
    a = ap.parse_args()
    reader = wiring.open_reader(a.kind, a.root)
    eps = reader.episodes(a.since, tuple(a.source))
    groups = defaultdict(list)
    for ep in eps:
        groups[(ep.source, ep.policy_version)].append(ep)
    print(f"{'source':<6} {'version':>7} {'attempts':>8} {'placed':>28}  causes")
    for (source, version), group in sorted(groups.items()):
        causes = Counter(ep.cause for ep in group if ep.cause)
        placed = rate(sum(ep.reward for ep in group), len(group))
        print(f"{source:<6} {version:>7} {len(group):>8} {placed:>28}  {dict(causes.most_common(3))}")
    stacked = stack.stack_steps(eps)
    if stacked:
        print(f"\n{'source':<6} {'version':>7} {'runs':>5} {'stacked':>28}  placed steps per level")
        for (source, version), steps in sorted(stacked.items()):
            built, runs = stack.stack_counts(steps, len(stack.ORDER))
            per_level = " | ".join(f"L{lvl} {rate(p, t)}" for lvl, (p, t) in stack.level_success(steps).items())
            print(f"{source:<6} {version:>7} {runs:>5} {rate(built, runs):>28}  {per_level}")
        print("Stack denominators include runs with at least one logged step.")
    if a.chart and not stacked:
        print("\nno stack runs to chart")
    elif a.chart:
        newest = stack.newest_versions(stacked)
        chart.write(
            a.chart,
            stack.rates_by_version(eps, len(stack.ORDER)),
            {key: stack.level_success(stacked[key]) for key in newest},
        )
        print(f"\nwrote {a.chart}")
    ids = {ep.id for ep in eps}
    suggested = Counter(r.suggested_cause for r in reader.reviews(a.since) if r.episode_id in ids)
    if suggested:
        print(f"\nmodel review causes: {dict(suggested.most_common(5))}")


if __name__ == "__main__":
    main()
