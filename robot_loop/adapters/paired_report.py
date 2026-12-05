"""Save paired trial evidence and render its reliability report."""

import json
from collections import defaultdict
from dataclasses import asdict
from pathlib import Path

from robot_loop.domain.log import from_line
from robot_loop.domain.reliability import (
    Pair,
    paired_gate,
    rate,
    stage_counts,
    zero_failure_runs,
)


def evaluate(path: Path, plan, looks, trials, **metadata):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(
            {
                "metadata": metadata,
                "holdout": [asdict(layout) for layout in plan],
                "looks": looks,
                "trials": [
                    dict(
                        layout=layout.id,
                        **{name: asdict(trial) for name, trial in arms.items()},
                    )
                    for layout, arms in trials
                ],
            },
            indent=2,
        )
        + "\n"
    )


def read_evaluation(path: Path):
    data = json.loads(path.read_text())
    expected = tuple(layout["id"] for layout in data["holdout"])
    trials = data["trials"]
    pairs = [
        Pair(
            row["layout"],
            *(
                (row.get(name) or {}).get("completed")
                for name in ("baseline", "candidate")
            ),
        )
        for row in trials
    ]
    return paired_gate(expected, pairs, tuple(data["looks"])), trials, len(expected)


def show(path: Path):
    gate, trials, planned = read_evaluation(path)
    print(f"{gate.decision}: {gate.reason} ({planned} planned pairs)")
    for look in gate.looks:
        print(
            f"  n={look.pairs}: {look.candidate_only} candidate-only, {look.baseline_only} baseline-only; "
            f"adjusted 95% discordant-win bounds [{look.lower:.1%}, {look.upper:.1%}]"
        )
    if gate.reason == "duplicate or unplanned layouts":
        return
    for name in ("baseline", "candidate"):
        arms = [r[name] for r in trials if r.get(name) is not None]
        observed = [
            arm["completed"] for arm in arms if type(arm.get("completed")) is bool
        ]
        print(
            f"{name} | full stack: {rate(sum(observed), len(observed))} | observed/planned {len(observed)}/{planned}"
        )
        first_stacks = sum(
            arm["completed"] is True
            and bool(arm.get("episodes"))
            and all(ep["outcome"] == "placed" for ep in arm["episodes"])
            for arm in arms
        )
        print(f"  full stack without retry: {rate(first_stacks, len(observed))}")
        steps = []
        for arm in arms:
            by_level = defaultdict(list)
            for ep in sorted(arm.get("episodes", ()), key=lambda row: row["time"]):
                by_level[ep["level"]].append(from_line(json.dumps(ep)))
            steps.extend(by_level.values())
        for retries in (False, True):
            metrics = stage_counts(steps, retries)
            text = " | ".join(
                f"{s} {rate(p, p + f)} ({u} unknown)"
                for s, (p, f, u) in metrics.items()
            )
            print(f"  {'with retry' if retries else 'first try'} | {text}")
    targets = ", ".join(
        f"{t:.3g} → {zero_failure_runs(t / 100)}" for t in (90, 99, 99.9)
    )
    print(f"Fixed-run zero-failure targets (one-sided 95%): {targets}")
