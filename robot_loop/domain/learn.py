"""Trains the next policy from source-weighted attempts.

Pick corrections are a least-squares fit per kind over where the block was seen; place corrections per kind@level cancel where blocks landed.
"""

import math
from collections import defaultdict
from statistics import fmean

from robot_loop.domain.judge import SEATED_MM
from robot_loop.domain.model import Correction, Episode
from robot_loop.domain.moves import DROP_CLEAR_MM, STUD_MM
from robot_loop.domain.policy import PLACE, SHARED, Policy, Slope
from robot_loop.domain.stack import is_reseat

MIN_SUCCESSES = 3
MIN_FIT = 10
DEFAULT_WEIGHTS = {"robot": 1.0, "sim": 0.2, "fake": 0.2}
UNKNOWN_SOURCE_WEIGHT = 0.2
LANDED_MM = 25.0
LANDED_OUTCOMES = ("placed", "not_seated", "dropped")
NOT_SEATED_SHARE = 0.2
PRESS_STEP_MM = 1.0
MAX_PRESS_MM = STUD_MM + DROP_CLEAR_MM  # one stud plus 1 mm; a 2 mm cap left every stud-high landing unseated
ALIGNED_MM = 3.0  # a brick this close to its target meets the studs below it


def weighted_mean(pairs: list[tuple[float, float]]) -> float:
    return sum(v * w for v, w in pairs) / sum(w for _, w in pairs)


def picked_truth(ep: Episode) -> dict | None:
    """The picked block's true pose: a flat pose, or the nearest brick of its kind; else None."""
    truth = ep.truth or {}
    if "x" in truth:
        return truth
    same = [
        b
        for b in truth.values()
        if isinstance(b, dict) and b.get("kind") == ep.block.kind
    ]
    if len(same) == 1:
        return same[0]
    if not same:
        return None
    # Two bricks share a kind. The one beside the seen pose is the one the cup went for.
    return min(
        same, key=lambda b: math.dist((b["x"], b["y"]), (ep.block.x, ep.block.y))
    )


def _seen_here(ep: Episode, brick: dict) -> bool:
    """True when `brick` is this attempt's block within 25 mm of the target, and it is the one that moved.

    A place or stack step picks a brick off the plate, so ``block.top`` is its body height and a brick more
    than 5 mm below seated is the one underneath. An unstack step's ``block.top`` is the tower, and the brick
    is set down on the plate, so it has to be lower than the tower it left."""
    t = ep.target
    if brick["kind"] != ep.block.kind or math.dist((brick["x"], brick["y"]), (t.x, t.y)) > LANDED_MM:
        return False
    if ep.task == "unstack":
        return brick["top"] <= ep.block.top - SEATED_MM
    return brick["top"] >= t.surface + ep.block.top - SEATED_MM


def landing_offset(ep: Episode) -> tuple[float, float] | None:
    """Where the cameras saw this brick relative to its target, when it is the one that moved. None otherwise."""
    t = ep.target
    near = [(b["x"] - t.x, b["y"] - t.y) for b in ep.seen if _seen_here(ep, b)]
    return min(near, key=lambda e: math.hypot(*e)) if near else None


def saw_landing(ep: Episode) -> bool:
    """True when the attempt has no after-view, or the cameras saw this brick on its target."""
    return not ep.seen or landing_offset(ep) is not None


def angle_counts(ep: Episode) -> bool:
    """A placed attempt's wrist angle counts when a true pose, or the cameras, back the mark."""
    return bool(ep.reward) and (picked_truth(ep) is not None or saw_landing(ep))


def label(ep: Episode) -> tuple[float, float] | None:
    """The pick correction this attempt shows was right: true minus seen, else the correction of a placed attempt, else None.

    A placed attempt with no true pose teaches nothing when the cameras saw the table and the brick is not on the target.
    A reseat grips where the cup let go, not where the cameras saw a block, so it shows none.
    """
    if is_reseat(ep):
        return None
    truth = picked_truth(ep)
    if truth is not None:
        return truth["x"] - ep.block.x, truth["y"] - ep.block.y
    if ep.reward and saw_landing(ep):
        return ep.correction.dx, ep.correction.dy
    return None


def fit(
    samples: list[tuple[float, float, float, float, float]],
) -> tuple[float, float, Slope | None]:
    """Fits dx and dy to (x, y, dx, dy, weight) samples: their means, and a slope about the mean place when there are enough samples spread in x and y."""
    total = sum(s[4] for s in samples)
    mx, my, mdx, mdy = (sum(s[i] * s[4] for s in samples) / total for i in range(4))
    if len(samples) < MIN_FIT:
        return mdx, mdy, None
    sxx = sum(w * (x - mx) ** 2 for x, _, _, _, w in samples)
    syy = sum(w * (y - my) ** 2 for _, y, _, _, w in samples)
    sxy = sum(w * (x - mx) * (y - my) for x, y, _, _, w in samples)
    det = sxx * syy - sxy**2
    if det <= 1e-6 * sxx * syy:
        return mdx, mdy, None

    def solve(i: int, mean: float) -> tuple[float, float]:
        sxd = sum(s[4] * (s[0] - mx) * (s[i] - mean) for s in samples)
        syd = sum(s[4] * (s[1] - my) * (s[i] - mean) for s in samples)
        return (syy * sxd - sxy * syd) / det, (sxx * syd - sxy * sxd) / det

    return mdx, mdy, Slope((mx, my), solve(2, mdx), solve(3, mdy))


def train_picks(
    episodes, old: Policy, weight
) -> tuple[dict[str, Correction], dict[str, Slope | None]]:
    """Per kind with enough labels, the fitted pick correction and its slope, None when there are too few to fit one."""
    samples, angles = defaultdict(list), defaultdict(list)
    for ep in episodes:
        d = label(ep)
        if d is not None:
            samples[ep.block.kind].append((ep.block.x, ep.block.y, *d, weight(ep)))
        if angle_counts(ep):
            angles[ep.block.kind].append((ep.correction.angle, weight(ep)))
    corrections, slopes = {}, {}
    for kind, s in samples.items():
        if len(s) < MIN_SUCCESSES:
            continue
        dx, dy, slopes[kind] = fit(s)
        a = angles[kind]
        angle = (
            weighted_mean(a)
            if len(a) >= MIN_SUCCESSES
            else old.corrections.get(kind, old.default).angle
        )
        corrections[kind] = Correction(dx, dy, angle)
    return corrections, slopes


def landing_error(ep: Episode) -> tuple[float, float] | None:
    """How far from its target the cameras saw the brick a stack step landed, or None when it did not.

    `dropped` counts with `placed` and `not_seated`: a brick at the right height within 25 mm is a landing the
    judge called a drop because it missed the 20 mm placed test. A brick more than 5 mm below seated is the one
    underneath, so it never counts."""
    if ep.task != "stack" or not ep.stack_id or ep.outcome not in LANDED_OUTCOMES:
        return None
    return landing_offset(ep)


def mean_landing_mm(steps: list[Episode]) -> float | None:
    """The mean distance from target of the bricks the steps landed where the cameras saw them, or None when none did."""
    errors = [math.hypot(*e) for e in map(landing_error, steps) if e is not None]
    return fmean(errors) if errors else None


def train_places(episodes, old: Policy, weight) -> dict[str, Correction]:
    """Per kind@level, the place correction that cancels the mean landing error.

    Press grows when bricks that landed over the studs still sit high; a brick that landed off them sits high at any press."""
    landed = defaultdict(list)
    for ep in episodes:
        error = landing_error(ep)
        if error is not None:
            landed[(ep.block.kind, ep.level)].append((ep, error, weight(ep)))
    out = {}
    for (kind, level), steps in landed.items():
        if len(steps) < MIN_SUCCESSES:
            continue
        aligned = [ep for ep, e, _ in steps if math.hypot(*e) <= ALIGNED_MM]
        high = sum(ep.outcome == "not_seated" for ep in aligned) / len(aligned) if aligned else 0.0
        press = old.place(kind, level).press
        out[f"{kind}@{level}"] = Correction(
            weighted_mean([(ep.place.dx - e[0], w) for ep, e, w in steps]),
            weighted_mean([(ep.place.dy - e[1], w) for ep, e, w in steps]),
            weighted_mean([(ep.place.angle, w) for ep, _, w in steps]),
            min(MAX_PRESS_MM, press + PRESS_STEP_MM)
            if high > NOT_SEATED_SHARE
            else press,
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

    picks, fitted = train_picks(episodes, old, weight)
    slopes = {**old.slopes, **fitted}
    shared_slope = old.slopes.get(SHARED)
    if shared_slope is not None:
        for kind in old.shared:
            if kind not in picks:
                slopes.setdefault(kind, shared_slope)
    corrections = {**old.corrections, **picks, **train_places(episodes, old, weight)}
    return Policy(
        version=old.version + 1,
        corrections={k: v for k, v in corrections.items() if k not in (SHARED, PLACE)},
        default=old.default,
        hover_mm=old.hover_mm,
        seat_mm=old.seat_mm,
        trained_on=sources,
        slopes={k: s for k, s in slopes.items() if s is not None and k != SHARED},
    )


def success_rate(episodes: list[Episode]) -> float:
    return fmean(ep.reward for ep in episodes) if episodes else 0.0
