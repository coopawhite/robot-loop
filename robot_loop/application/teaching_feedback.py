"""Train, evaluate and select the baseline for the next sandbox round."""

from dataclasses import asdict, dataclass

from robot_loop.application.paired import paired_trials
from robot_loop.domain.reliability import Pair, paired_gate, wilson


@dataclass(frozen=True)
class Suite:
    name: str
    cases: tuple
    minimum_completion: float


@dataclass(frozen=True)
class Round:
    development: tuple
    holdout: tuple[Suite, ...]


@dataclass(frozen=True)
class Measurement:
    suite: str
    planned: int
    observed: int
    baseline_completed: int
    candidate_completed: int
    candidate_interval: tuple[float, float]
    paired: str
    passes: bool


@dataclass(frozen=True)
class Result:
    baseline: str
    candidate: str
    next_baseline: str
    measurements: tuple[Measurement, ...]


def _check_schedule(rounds):
    development = {case.id for round_ in rounds for case in round_.development}
    held_out = set()
    for round_ in rounds:
        if not round_.development or not round_.holdout:
            raise ValueError("each round needs development cases and holdout suites")
        if len({suite.name for suite in round_.holdout}) != len(round_.holdout):
            raise ValueError("suite names must be unique within a round")
        for suite in round_.holdout:
            if not suite.cases or not 0 < suite.minimum_completion < 1:
                raise ValueError(
                    "each suite needs cases and a completion floor between 0 and 1"
                )
            for case in suite.cases:
                if case.id in development or case.id in held_out:
                    raise ValueError(
                        "holdout IDs must be fresh and excluded from development"
                    )
                held_out.add(case.id)


def _measure(suite, baseline, candidate, observe):
    pairs = []
    for case, arms in paired_trials(suite.cases, baseline, candidate, observe):
        setup = asdict(case)

        def valid(trial, setup=setup):
            return (
                trial.completed
                if trial.setup == setup and type(trial.completed) is bool
                else None
            )

        pairs.append(Pair(case.id, valid(arms["baseline"]), valid(arms["candidate"])))
    observed = [p for p in pairs if p.baseline is not None and p.candidate is not None]
    planned = len(pairs)
    k = sum(p.candidate for p in observed)
    bounds = wilson(k, len(observed))
    gate = paired_gate(tuple(p.layout for p in pairs), pairs, (planned,))
    return Measurement(
        suite.name,
        planned,
        len(observed),
        sum(p.baseline for p in observed),
        k,
        bounds,
        gate.decision,
        gate.decision == "promote" and bounds[0] >= suite.minimum_completion,
    )


def teach_sandbox(baseline: str, rounds, train, observe):
    """Yield decisions; accepted frozen versions feed the next round."""
    rounds = tuple(rounds)
    _check_schedule(rounds)
    for round_ in rounds:
        candidate = train(baseline, round_.development)
        if not candidate or candidate == baseline:
            raise ValueError("training must return a distinct frozen candidate version")
        measurements = tuple(
            _measure(suite, baseline, candidate, observe) for suite in round_.holdout
        )
        next_baseline = candidate if all(m.passes for m in measurements) else baseline
        yield Result(baseline, candidate, next_baseline, measurements)
        baseline = next_baseline
