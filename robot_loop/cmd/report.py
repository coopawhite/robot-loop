"""Prints success per source and policy version, the stack rate and placed steps per level, and the top causes.

uv run python -m robot_loop.cmd.report [--from basin|r2|local] [--since TIME]
"""

import argparse
from collections import Counter, defaultdict

from robot_loop.cmd import wiring
from robot_loop.domain import stack
from robot_loop.domain.learn import success_rate


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="kind", choices=wiring.READERS, default="basin")
    ap.add_argument("--root", default="outputs/telemetry", help="folder for --from local")
    ap.add_argument("--since", help="ISO 8601 time; older attempts are ignored")
    a = ap.parse_args()
    reader = wiring.open_reader(a.kind, a.root)
    eps = reader.episodes(a.since)
    groups = defaultdict(list)
    for ep in eps:
        groups[(ep.source, ep.policy_version)].append(ep)
    print(f"{'source':<6} {'version':>7} {'attempts':>8} {'placed':>7}  causes")
    for (source, version), group in sorted(groups.items()):
        causes = Counter(ep.cause for ep in group if ep.cause)
        print(f"{source:<6} {version:>7} {len(group):>8} {success_rate(group):>7.0%}  {dict(causes.most_common(3))}")
    stacked = {k: [ep for ep in g if ep.task == "stack" and ep.stack_id] for k, g in groups.items()}
    if any(stacked.values()):
        print(f"\n{'source':<6} {'version':>7} {'runs':>5} {'stacked':>8}  placed steps per level")
        for (source, version), steps in sorted(stacked.items()):
            if steps:
                runs = len({ep.stack_id for ep in steps})
                levels = defaultdict(list)
                for ep in steps:
                    levels[ep.level].append(ep.reward)
                per_level = " ".join(f"L{lvl} {sum(r)}/{len(r)}" for lvl, r in sorted(levels.items()))
                print(f"{source:<6} {version:>7} {runs:>5} {stack.stack_rate(steps, len(stack.ORDER)):>8.0%}  {per_level}")
    ids = {ep.id for ep in eps}
    suggested = Counter(r.suggested_cause for r in reader.reviews(a.since) if r.episode_id in ids)
    if suggested:
        print(f"\nmodel review causes: {dict(suggested.most_common(5))}")


if __name__ == "__main__":
    main()
