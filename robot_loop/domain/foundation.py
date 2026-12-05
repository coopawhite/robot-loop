"""Shares one camera correction across block kinds. A kind with enough of its own attempts keeps its own fit."""

from collections import defaultdict

from robot_loop.domain.learn import (
    DEFAULT_WEIGHTS,
    MIN_SUCCESSES,
    UNKNOWN_SOURCE_WEIGHT,
    fit,
    label,
    train,
    train_places,
    weighted_mean,
)
from robot_loop.domain.model import Correction, Episode
from robot_loop.domain.policy import SHARED, Policy


def at(x: float, y: float, dx: float, dy: float, slope) -> tuple[float, float]:
    """The shared correction at (x, y): its mean, plus its slope away from the mean place."""
    if slope is None:
        return dx, dy
    px, py = x - slope.at[0], y - slope.at[1]
    return dx + slope.dx[0] * px + slope.dx[1] * py, dy + slope.dy[0] * px + slope.dy[1] * py


def _residual(rows, dx: float, dy: float, slope) -> tuple[float, float]:
    return (
        weighted_mean([(row[2] - at(row[0], row[1], dx, dy, slope)[0], row[4]) for row in rows]),
        weighted_mean([(row[3] - at(row[0], row[1], dx, dy, slope)[1], row[4]) for row in rows]),
    )


def _retarget(kept: Correction, old_star: Correction, dx: float, dy: float) -> Correction:
    """The kind's offset from the shared correction, expressed at the new centre."""
    return Correction(dx + kept.dx - old_star.dx, dy + kept.dy - old_star.dy, kept.angle, kept.press)


def train_foundation(
    episodes: list[Episode],
    old: Policy,
    sources: tuple[str, ...] = (),
    weights: dict[str, float] | None = None,
) -> Policy:
    """The next policy. Kinds with too few attempts use the camera correction fitted on all of them."""
    weights = {**DEFAULT_WEIGHTS, **(weights or {})}

    def weight(ep: Episode) -> float:
        return weights.get(ep.source, UNKNOWN_SOURCE_WEIGHT)

    samples, angles = defaultdict(list), defaultdict(list)
    for ep in episodes:
        seen = label(ep)
        if seen is not None:
            samples[ep.block.kind].append((ep.block.x, ep.block.y, *seen, weight(ep)))
        if ep.reward:
            angles[ep.block.kind].append((ep.correction.angle, weight(ep)))
    pooled = [row for rows in samples.values() for row in rows]
    if len(pooled) < MIN_SUCCESSES:
        return train(episodes, old, sources, weights)

    sdx, sdy, slope = fit(pooled)
    corrections = dict(old.corrections)
    slopes = {kind: s for kind, s in old.slopes.items() if kind != SHARED}
    shared: list[str] = []
    refit: set[str] = set()
    for kind, rows in samples.items():
        if len(rows) < MIN_SUCCESSES:
            continue
        refit.add(kind)
        dx, dy, own = fit(rows)
        ang = angles[kind]
        angle = weighted_mean(ang) if len(ang) >= MIN_SUCCESSES else old.corrections.get(kind, old.default).angle
        if own is not None:
            corrections[kind] = Correction(dx, dy, angle)
            slopes[kind] = own
            continue
        rdx, rdy = _residual(rows, sdx, sdy, slope)
        corrections[kind] = Correction(sdx + rdx, sdy + rdy, angle)
        slopes.pop(kind, None)
        if slope is not None:
            shared.append(kind)
    old_star = old.corrections.get(SHARED)
    old_slope = old.slopes.get(SHARED)
    for kind in old.shared:
        if kind in refit or kind not in corrections:
            continue
        if slope is not None and old_star is not None:
            corrections[kind] = _retarget(corrections[kind], old_star, sdx, sdy)
            slopes.pop(kind, None)
            shared.append(kind)
        elif old_slope is not None:
            slopes[kind] = old_slope
    corrections[SHARED] = Correction(sdx, sdy)
    if slope is not None:
        slopes[SHARED] = slope
    return Policy(
        version=old.version + 1,
        corrections={**corrections, **train_places(episodes, old, weight)},
        default=old.default,
        hover_mm=old.hover_mm,
        seat_mm=old.seat_mm,
        trained_on=sources,
        slopes=slopes,
        shared=tuple(sorted(shared)),
    )
