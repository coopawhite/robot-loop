"""Render optional stack checkpoint diagnostics for paired task evidence."""

import json
from collections import defaultdict

from robot_loop.adapters.paired_report import ARMS
from robot_loop.domain.log import from_line
from robot_loop.domain.reliability import rate
from robot_loop.domain.stack_reliability import stage_counts


def show(trials):
    for arm in ARMS:
        observations = [trial for row in trials if (trial := row.get(arm)) is not None]
        observed = sum(type(trial.get("completed")) is bool for trial in observations)
        first_stacks = 0
        steps = []
        for trial in observations:
            episodes = (trial.get("evidence") or trial).get("episodes", ())
            first_stacks += bool(
                trial["completed"] is True
                and episodes
                and all(ep["outcome"] == "placed" for ep in episodes)
            )
            grouped = defaultdict(list)
            for ep in sorted(episodes, key=lambda row: row["time"]):
                grouped[ep["level"]].append(from_line(json.dumps(ep)))
            steps.extend(grouped.values())
        print(f"{arm} | full stack without retry: {rate(first_stacks, observed)}")
        for retries in (False, True):
            metrics = stage_counts(steps, retries)
            text = " | ".join(
                f"{s} {rate(p, p + f)} ({u} unknown)"
                for s, (p, f, u) in metrics.items()
            )
            print(f"  {'with retry' if retries else 'first try'} | {text}")
