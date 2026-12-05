"""Task reliability counts and a paired sequential comparison."""

import math
from dataclasses import dataclass


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    """Wilson score interval for a binomial proportion."""
    if n == 0:
        return 0.0, 1.0
    p = k / n
    scale = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / scale
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / scale
    return max(0.0, centre - half), min(1.0, centre + half)


def rate(k: int, n: int) -> str:
    if n == 0:
        return "0/0 (no observations)"
    lo, hi = wilson(k, n)
    return f"{k}/{n} {k / n:.1%} [{lo:.1%}, {hi:.1%}]"


def zero_failure_runs(target: float) -> int:
    """Fixed sample size for a one-sided 95% exact zero-failure claim."""
    return math.ceil(math.log(0.05) / math.log(target))


@dataclass(frozen=True)
class Pair:
    layout: str
    baseline: bool | None
    candidate: bool | None


@dataclass(frozen=True)
class Look:
    pairs: int
    candidate_only: int
    baseline_only: int
    lower: float
    upper: float


@dataclass(frozen=True)
class Gate:
    decision: str
    looks: tuple[Look, ...]
    reason: str


def _lower(wins: int, trials: int, alpha: float) -> float:
    """Invert the exact upper binomial tail for a one-sided lower bound."""
    if wins == 0:
        return 0.0
    lo, hi = 0.0, 1.0
    terms = [(i, math.log(math.comb(trials, i))) for i in range(wins, trials + 1)]
    for _ in range(45):
        p = (lo + hi) / 2
        log_p, log_q = math.log(p), math.log1p(-p)
        tail = math.fsum(
            math.exp(c + i * log_p + (trials - i) * log_q) for i, c in terms
        )
        if tail < alpha:
            lo = p
        else:
            hi = p
    return (lo + hi) / 2


def paired_gate(
    expected: tuple[str, ...], pairs: list[Pair], looks: tuple[int, ...]
) -> Gate:
    """Compare complete matched prefixes at predeclared sample sizes."""
    if not expected or len(set(expected)) != len(expected):
        raise ValueError("the plan must name unique held-out layouts")
    if (
        not looks
        or looks != tuple(sorted(set(looks)))
        or looks[0] < 1
        or looks[-1] != len(expected)
    ):
        raise ValueError(
            "looks must be increasing and finish at the planned sample size"
        )

    indexed = {pair.layout: pair for pair in pairs}
    if len(indexed) != len(pairs) or indexed.keys() - set(expected):
        return Gate("abstain", (), "duplicate or unplanned layouts")
    if any(
        value is not None and type(value) is not bool
        for p in pairs
        for value in (p.baseline, p.candidate)
    ):
        return Gate("abstain", (), "outcomes must be explicit booleans or missing")

    observed = []
    alpha = 0.05 / (2 * len(looks))
    for count in looks:
        prefix = [indexed.get(layout) for layout in expected[:count]]
        if any(p is None or p.baseline is None or p.candidate is None for p in prefix):
            return Gate("abstain", tuple(observed), "incomplete planned look")
        wins = sum(p.candidate and not p.baseline for p in prefix)
        losses = sum(p.baseline and not p.candidate for p in prefix)
        lo = _lower(wins, wins + losses, alpha)
        hi = 1 - _lower(losses, wins + losses, alpha)
        observed.append(Look(count, wins, losses, lo, hi))
        if lo > 0.5:
            return Gate(
                "promote",
                tuple(observed),
                "candidate wins a majority of discordant pairs",
            )
        if hi < 0.5:
            return Gate(
                "reject",
                tuple(observed),
                "baseline wins a majority of discordant pairs",
            )
    return Gate("abstain", tuple(observed), "bound did not cross 50%")
