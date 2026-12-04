"""Trains the next policy: for each block kind, the source-weighted average correction of the attempts that worked."""

from collections import defaultdict
from statistics import fmean

from robot_loop.domain.model import Correction, Episode
from robot_loop.domain.policy import Policy

MIN_SUCCESSES = 3
DEFAULT_WEIGHTS = {"robot": 1.0, "sim": 0.2, "fake": 0.2}
UNKNOWN_SOURCE_WEIGHT = 0.2


def weighted_mean(pairs: list[tuple[float, float]]) -> float:
    return sum(v * w for v, w in pairs) / sum(w for _, w in pairs)


def train(
    episodes: list[Episode],
    old: Policy,
    sources: tuple[str, ...] = (),
    weights: dict[str, float] | None = None,
) -> Policy:
    weights = {**DEFAULT_WEIGHTS, **(weights or {})}
    wins = defaultdict(list)
    for ep in episodes:
        if ep.reward:
            wins[ep.block.kind].append(
                (ep.correction, weights.get(ep.source, UNKNOWN_SOURCE_WEIGHT))
            )
    corrections = dict(old.corrections)
    for kind, cs in wins.items():
        if len(cs) >= MIN_SUCCESSES:
            corrections[kind] = Correction(
                weighted_mean([(c.dx, w) for c, w in cs]),
                weighted_mean([(c.dy, w) for c, w in cs]),
                weighted_mean([(c.angle, w) for c, w in cs]),
            )
    return Policy(
        version=old.version + 1,
        corrections=corrections,
        default=old.default,
        hover_mm=old.hover_mm,
        trained_on=sources,
    )


def success_rate(episodes: list[Episode]) -> float:
    return fmean(ep.reward for ep in episodes) if episodes else 0.0
