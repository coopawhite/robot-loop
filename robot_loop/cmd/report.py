"""Prints success per source and version, or writes the reliability snapshot or the pitch chart.

uv run python -m robot_loop.cmd.report [--from basin|r2|local] [--since TIME] [--json] [--out PATH] [--chart PATH]
"""

import argparse
import json
from collections import Counter, defaultdict
from datetime import UTC, datetime
from pathlib import Path

from robot_loop.adapters import chart
from robot_loop.cmd import wiring
from robot_loop.domain import stack
from robot_loop.domain.learn import success_rate
from robot_loop.domain.reliability import snapshot

SNAPSHOT = "site/public/reliability.json"


def document(episodes, reviews, generated_at: str) -> dict:
    return {"generated_at": generated_at, **snapshot(episodes, reviews)}


def write_snapshot(episodes, reviews, path: str) -> None:
    doc = document(episodes, reviews, datetime.now(UTC).isoformat())
    body = json.dumps(doc, indent=2) + "\n"
    if path == "-":
        print(body, end="")
        return
    dest = Path(path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(body)
    runs = sum(row["runs"] for row in doc["stack_rates"])
    print(f"wrote {path} ({len(episodes)} attempts, {runs} stack runs)")


def write_chart(episodes, path: Path) -> None:
    stacked = stack.stack_steps(episodes)
    if not stacked:
        print("\nno stack runs to chart")
        return
    newest = stack.newest_versions(stacked)
    chart.write(
        path,
        stack.rates_by_version(episodes, len(stack.ORDER)),
        {key: stack.level_success(stacked[key]) for key in newest},
    )
    print(f"\nwrote {path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="kind", choices=wiring.READERS, default="basin")
    ap.add_argument(
        "--root", default="outputs/telemetry", help="folder for --from local"
    )
    ap.add_argument("--since", help="ISO 8601 time; older attempts are ignored")
    ap.add_argument("--json", action="store_true", help=f"write {SNAPSHOT}")
    ap.add_argument("--out", help="snapshot path, or - for stdout")
    ap.add_argument(
        "--chart",
        type=Path,
        help="a PNG file for the stack rate per version and step success per level",
    )
    a = ap.parse_args()
    reader = wiring.open_reader(a.kind, a.root)
    eps = reader.episodes(a.since)
    if a.json or a.out:
        write_snapshot(eps, reader.reviews(a.since), a.out or SNAPSHOT)
    else:
        groups = defaultdict(list)
        for ep in eps:
            groups[(ep.source, ep.policy_version)].append(ep)
        print(f"{'source':<6} {'version':>7} {'attempts':>8} {'placed':>7}  causes")
        for (source, version), group in sorted(groups.items()):
            causes = Counter(ep.cause for ep in group if ep.cause)
            print(
                f"{source:<6} {version:>7} {len(group):>8} {success_rate(group):>7.0%}  {dict(causes.most_common(3))}"
            )
        stacked = stack.stack_steps(eps)
        if stacked:
            print(
                f"\n{'source':<6} {'version':>7} {'runs':>5} {'stacked':>8}  placed steps per level"
            )
            for (source, version), steps in sorted(stacked.items()):
                runs = len({ep.stack_id for ep in steps})
                per_level = " ".join(
                    f"L{lvl} {p}/{t}"
                    for lvl, (p, t) in stack.level_success(steps).items()
                )
                print(
                    f"{source:<6} {version:>7} {runs:>5} {stack.stack_rate(steps, len(stack.ORDER)):>8.0%}  {per_level}"
                )
        ids = {ep.id for ep in eps}
        suggested = Counter(
            r.suggested_cause for r in reader.reviews(a.since) if r.episode_id in ids
        )
        if suggested:
            print(f"\nmodel review causes: {dict(suggested.most_common(5))}")
    if a.chart:
        write_chart(eps, a.chart)


if __name__ == "__main__":
    main()
