"""Trains the next policy from source-weighted attempts.

Pick corrections average those of placed attempts per kind; place corrections per kind@level cancel where blocks landed.
"""

import math
from collections import defaultdict
from statistics import fmean

from robot_loop.domain.judge import SEATED_MM
from robot_loop.domain.model import Correction, Episode
from robot_loop.domain.policy import Policy

MIN_SUCCESSES = 3
DEFAULT_WEIGHTS = {"robot": 1.0, "sim": 0.2, "fake": 0.2}
UNKNOWN_SOURCE_WEIGHT = 0.2
LANDED_MM = 15.0
LANDED_OUTCOMES = ("placed", "not_seated")
NOT_SEATED_SHARE = 0.2
PRESS_STEP_MM = 1.0
MAX_PRESS_MM = 6.0  # less than the 6.8 mm studs


def weighted_mean(pairs: list[tuple[float, float]]) -> float:
    return sum(v * w for v, w in pairs) / sum(w for _, w in pairs)


def landing_error(ep: Episode) -> tuple[float, float] | None:
    """How far from its target the cameras saw the brick a stack step placed, or None when the step didn't place it.

    A seen brick counts only when its top is no more than 5 mm below seated, so the brick underneath never does."""
    if ep.task != "stack" or not ep.stack_id or ep.outcome not in LANDED_OUTCOMES:
        return None
    t = ep.target
    seated = t.surface + ep.block.top  # a stack step picks a brick standing on the plate
    near = [
        (b["x"] - t.x, b["y"] - t.y)
        for b in ep.seen
        if b["kind"] == ep.block.kind
        and math.dist((b["x"], b["y"]), (t.x, t.y)) <= LANDED_MM
        and b["top"] >= seated - SEATED_MM
    ]
    return min(near, key=lambda e: math.hypot(*e)) if near else None


def train_picks(episodes, weight) -> dict[str, Correction]:
    """Per kind, the mean pick correction of the attempts that placed their block."""
    wins = defaultdict(list)
    for ep in episodes:
        if ep.reward:
            wins[ep.block.kind].append((ep.correction, weight(ep)))
    return {
        kind: Correction(
            weighted_mean([(c.dx, w) for c, w in cs]),
            weighted_mean([(c.dy, w) for c, w in cs]),
            weighted_mean([(c.angle, w) for c, w in cs]),
        )
        for kind, cs in wins.items()
        if len(cs) >= MIN_SUCCESSES
    }


def train_places(episodes, old: Policy, weight) -> dict[str, Correction]:
    """Per kind@level, the place correction that cancels the mean landing error, pressing harder when blocks sit high."""
    landed = defaultdict(list)
    for ep in episodes:
        error = landing_error(ep)
        if error is not None:
            landed[(ep.block.kind, ep.level)].append((ep, error, weight(ep)))
    out = {}
    for (kind, level), steps in landed.items():
        if len(steps) < MIN_SUCCESSES:
            continue
        high = sum(ep.outcome == "not_seated" for ep, _, _ in steps) / len(steps)
        press = old.place(kind, level).press
        out[f"{kind}@{level}"] = Correction(
            weighted_mean([(ep.place.dx - e[0], w) for ep, e, w in steps]),
            weighted_mean([(ep.place.dy - e[1], w) for ep, e, w in steps]),
            weighted_mean([(ep.place.angle, w) for ep, _, w in steps]),
            min(MAX_PRESS_MM, press + PRESS_STEP_MM) if high > NOT_SEATED_SHARE else press,
        )
    return out


def train(
    episodes: list[Episode],
    old: Policy,
    sources: tuple[str, ...] = (),
    weights: dict[str, float] | None = None,
) -> Policy:
    weights = {**DEFAULT_WEIGHTS, **(weights or {})}

    def weight(ep: Episode) -> float:
        return weights.get(ep.source, UNKNOWN_SOURCE_WEIGHT)

    return Policy(
        version=old.version + 1,
        corrections={**old.corrections, **train_picks(episodes, weight), **train_places(episodes, old, weight)},
        default=old.default,
        hover_mm=old.hover_mm,
        seat_mm=old.seat_mm,
        trained_on=sources,
    )


def success_rate(episodes: list[Episode]) -> float:
    return fmean(ep.reward for ep in episodes) if episodes else 0.0
