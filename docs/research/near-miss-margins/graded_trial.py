"""Evaluate optional task feedback in two synthetic robot teaching tasks."""

import argparse
import math
import random
from collections.abc import Callable
from dataclasses import dataclass
from statistics import fmean

from measure import rate

REPLICATES = 40
TRAIN_REPEATS = 2
DEV_REPEATS = 24
HOLDOUT_REPEATS = 200
MODES = ("binary", "tie-break", "grade")


@dataclass(frozen=True)
class Task:
    name: str
    observations: tuple[int, ...]
    actions: tuple[int, ...]
    sample: Callable[[int, int, tuple[float, float]], tuple[bool, float | None]]


def docking(observation, action, noise):
    target = (-1.8, 1.3, -0.7, 0.4, 1.9, -1.1)[observation]
    error = abs(action - target + 0.65 * noise[0])
    return error <= 0.30, -error


# Each map supplies clearance and travel time for its five allowed routes.
ROUTES = (
    ((-0.5, 3), (0.1, 3), (0.8, 6), (0.7, 4), (0.3, 5)),
    ((0.5, 4), (0.0, 3), (0.8, 7), (0.1, 5), (0.4, 5)),
    ((0.1, 4), (0.8, 5), (0.5, 6), (0.0, 3), (0.2, 4)),
    ((0.0, 3), (0.3, 5), (0.6, 4), (0.8, 8), (0.1, 4)),
    ((0.4, 5), (0.6, 7), (0.3, 6), (0.4, 4), (0.5, 4)),
    ((0.9, 7), (0.1, 4), (0.1, 3), (0.4, 4), (0.0, 4)),
)


def navigation(observation, action, noise):
    clearance, travel = ROUTES[observation][action]
    clearance += 0.55 * noise[0]
    travel += noise[1]
    return clearance > 0 and travel < 5, clearance


def missing(observation, action, noise):
    return docking(observation, action, noise)[0], None


def flat(observation, action, noise):
    return docking(observation, action, noise)[0], 0.0


TASKS = (
    Task("docking residual", tuple(range(6)), (-2, -1, 0, 1, 2), docking),
    Task("navigation clearance", tuple(range(6)), tuple(range(5)), navigation),
    Task("missing feedback control", tuple(range(6)), (-2, -1, 0, 1, 2), missing),
    Task("flat feedback control", tuple(range(6)), (-2, -1, 0, 1, 2), flat),
)


def collect(task, seed, repeats):
    rng = random.Random(seed)
    return {
        observation: [
            {action: task.sample(observation, action, noise) for action in task.actions}
            for noise in ((rng.gauss(0, 1), rng.gauss(0, 1)) for _ in range(repeats))
        ]
        for observation in task.observations
    }


def fit(log, actions):
    binary = {}
    grade = {}
    tie_break = {}
    for observation, rows in log.items():
        successes = {
            action: fmean(row[action][0] for row in rows) for action in actions
        }
        binary[observation] = max(actions, key=successes.__getitem__)
        available = all(
            score is not None and math.isfinite(score)
            for row in rows
            for _, score in row.values()
        )
        if available:
            scores = {
                action: fmean(row[action][1] for row in rows) for action in actions
            }
            grade[observation] = max(
                actions, key=lambda action: (scores[action], successes[action])
            )
            tie_break[observation] = max(
                actions, key=lambda action: (successes[action], scores[action])
            )
        else:
            grade[observation] = tie_break[observation] = binary[observation]
    return dict(zip(MODES, (binary, tie_break, grade)))


def evaluate(policy, log):
    return [
        row[policy[observation]][0] for observation, rows in log.items() for row in rows
    ]


def select(policies, development):
    return max(MODES, key=lambda mode: sum(evaluate(policies[mode], development)))


def run(task, replicate, training_repeats):
    log = collect(task, 1000 + replicate, training_repeats)
    policies = fit(log, task.actions)
    development = collect(task, 10000 + replicate, DEV_REPEATS)
    selected = select(policies, development)
    holdout = collect(task, 100000 + replicate, HOLDOUT_REPEATS)
    baseline = evaluate(policies["binary"], holdout)
    candidate = evaluate(policies[selected], holdout)
    wins = sum(after and not before for before, after in zip(baseline, candidate))
    losses = sum(before and not after for before, after in zip(baseline, candidate))
    return (
        selected,
        sum(baseline),
        sum(candidate),
        wins,
        losses,
        sum(evaluate(policies["tie-break"], holdout)),
        sum(evaluate(policies["grade"], holdout)),
    )


def bootstrap(values):
    rng = random.Random(301)
    means = sorted(fmean(rng.choices(values, k=len(values))) for _ in range(5000))
    return means[125], means[4874]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--training-repeats", type=int, default=TRAIN_REPEATS)
    args = parser.parse_args()
    if args.training_repeats < 1:
        parser.error("--training-repeats must be positive")

    for task in TASKS:
        print(
            "Training episodes per replicate:",
            args.training_repeats * len(task.actions) * len(task.observations),
        )
        results = [
            run(task, replicate, args.training_repeats)
            for replicate in range(REPLICATES)
        ]
        per_replicate = len(task.observations) * HOLDOUT_REPEATS
        total = per_replicate * REPLICATES
        print(task.name)
        for mode in MODES:
            print(
                "development selected",
                mode,
                rate(sum(row[0] == mode for row in results), REPLICATES),
            )
        for index, label in enumerate(
            (
                "binary",
                "optional",
                "wins",
                "losses",
                "fixed tie-break",
                "fixed grade-only",
            ),
            start=1,
        ):
            counts = [row[index] for row in results]
            lower, upper = bootstrap([count / per_replicate for count in counts])
            print(
                f"{label}: {sum(counts)}/{total} {sum(counts) / total:.2%} [{lower:.2%}, {upper:.2%}]"
            )
        deltas = [(row[3] - row[4]) / per_replicate for row in results]
        lower, upper = bootstrap(deltas)
        print(f"paired effect {fmean(deltas):+.2%} [{lower:+.2%}, {upper:+.2%}]")


if __name__ == "__main__":
    main()
