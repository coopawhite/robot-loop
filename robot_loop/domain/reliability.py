"""Counts the reliability page reads off attempts and model reviews."""

import math
from collections import Counter, defaultdict

from robot_loop.domain.model import Episode, Review
from robot_loop.domain.stack import ORDER, stack_rate

SOURCES = ("robot", "sim", "fake")
KINDS = ("khaki_tall_2x4", "off_white_2x4", "yellow_2x4")
# placed, dropped and not_seated have left the start pose. not_lifted and move_failed have not.
PICKED = frozenset({"placed", "dropped", "not_seated"})


def _rank(value: str, known: tuple[str, ...]) -> tuple:
    return (known.index(value) if value in known else len(known), value)


def _share(num: int, den: int) -> float:
    return round(num / den, 6) if den else 0.0


def pick_error_mm(ep: Episode) -> float | None:
    """Millimetres from the seen pose to that brick's true pose. Two of one kind use the nearer true pose."""
    truth = ep.truth or {}
    if "x" in truth and "y" in truth:
        return math.hypot(
            float(truth["x"]) - ep.block.x, float(truth["y"]) - ep.block.y
        )
    same = [
        b
        for b in truth.values()
        if isinstance(b, dict)
        and b.get("kind") == ep.block.kind
        and "x" in b
        and "y" in b
    ]
    if not same:
        return None
    nearest = min(
        same,
        key=lambda b: math.hypot(
            float(b["x"]) - ep.block.x, float(b["y"]) - ep.block.y
        ),
    )
    return math.hypot(
        float(nearest["x"]) - ep.block.x, float(nearest["y"]) - ep.block.y
    )


def _runs(episodes: list[Episode]) -> tuple[int, int]:
    steps = [ep for ep in episodes if ep.task == "stack" and ep.stack_id]
    run_ids = {ep.stack_id for ep in steps}
    built = {ep.stack_id for ep in steps if ep.level == len(ORDER) - 1 and ep.reward}
    return len(built), len(run_ids)


def _by_count(counts: Counter) -> list[tuple]:
    return sorted(counts.items(), key=lambda item: (-item[1], item[0]))


def snapshot(episodes: list[Episode], reviews: list[Review]) -> dict:
    """Shares and counts per source and policy version. The caller passes the newest row per attempt."""
    groups = defaultdict(list)
    for ep in episodes:
        groups[(ep.source, ep.policy_version)].append(ep)

    stack_rates, steps, kinds, attempts = [], [], [], []
    outcomes, causes = [], []
    grouped = sorted(
        groups.items(), key=lambda kv: (kv[0][1], _rank(kv[0][0], SOURCES))
    )
    for (source, version), group in grouped:
        stacked, runs = _runs(group)
        if runs:
            stack_rates.append(
                {
                    "source": source,
                    "version": version,
                    "runs": runs,
                    "stacked": stacked,
                    "rate": round(stack_rate(group, len(ORDER)), 6),
                }
            )
        by_step, by_kind = defaultdict(list), defaultdict(list)
        for ep in group:
            by_kind[ep.block.kind].append(ep)
            if ep.task == "stack" and ep.stack_id:
                by_step[(ep.level, ep.block.kind)].append(ep)
        step_keys = sorted(by_step, key=lambda key: (key[0], _rank(key[1], KINDS)))
        for level, kind in step_keys:
            rows = by_step[(level, kind)]
            placed = sum(ep.reward for ep in rows)
            steps.append(
                {
                    "source": source,
                    "version": version,
                    "level": level,
                    "kind": kind,
                    "attempts": len(rows),
                    "placed": placed,
                    "rate": _share(placed, len(rows)),
                }
            )
        for kind in sorted(by_kind, key=lambda name: _rank(name, KINDS)):
            rows = by_kind[kind]
            placed = sum(ep.reward for ep in rows)
            kinds.append(
                {
                    "source": source,
                    "version": version,
                    "kind": kind,
                    "attempts": len(rows),
                    "placed": placed,
                    "rate": _share(placed, len(rows)),
                }
            )
        picked = sum(ep.outcome in PICKED for ep in group)
        placed = sum(ep.reward for ep in group)
        attempts.append(
            {
                "source": source,
                "version": version,
                "attempts": len(group),
                "picked": picked,
                "placed": placed,
                "pick_rate": _share(picked, len(group)),
                "place_rate": _share(placed, len(group)),
            }
        )
        failed = Counter(ep.outcome for ep in group if not ep.reward)
        for outcome, n in _by_count(failed):
            outcomes.append(
                {"source": source, "version": version, "outcome": outcome, "n": n}
            )
        labelled = Counter(ep.cause for ep in group if ep.cause)
        for cause, n in _by_count(labelled):
            causes.append(
                {"source": source, "version": version, "cause": cause, "n": n}
            )

    by_id = {ep.id: ep for ep in episodes}
    latest: dict[str, Review] = {}
    for review in reviews:
        latest[review.episode_id] = review
    suggested: dict[tuple, int] = defaultdict(int)
    for review in latest.values():
        ep = by_id.get(review.episode_id)
        if ep is not None and review.suggested_cause:
            suggested[(ep.source, ep.policy_version, review.suggested_cause)] += 1
    review_rows = [
        {"source": source, "version": version, "suggested_cause": cause, "n": n}
        for (source, version, cause), n in sorted(
            suggested.items(),
            key=lambda kv: (kv[0][1], _rank(kv[0][0], SOURCES), -kv[1], kv[0][2]),
        )
    ]

    by_batch = defaultdict(list)
    unbatched = 0
    for ep in episodes:
        if ep.batch_id:
            by_batch[(ep.batch_id, ep.source, ep.policy_version)].append(ep)
        else:
            unbatched += 1
    batches = []
    for (batch_id, source, version), group in by_batch.items():
        placed = sum(ep.reward for ep in group)
        stacked, runs = _runs(group)
        row = {
            "batch_id": batch_id,
            "source": source,
            "version": version,
            "started_at": min(ep.time for ep in group),
            "attempts": len(group),
            "placed": placed,
            "rate": _share(placed, len(group)),
        }
        if runs:
            row["runs"] = runs
            row["stacked"] = stacked
            row["stack_rate"] = round(stack_rate(group, len(ORDER)), 6)
        batches.append(row)
    batches.sort(
        key=lambda row: (
            row["started_at"],
            row["batch_id"],
            _rank(row["source"], SOURCES),
            row["version"],
        )
    )

    samples = defaultdict(list)
    for ep in episodes:
        mm = pick_error_mm(ep)
        if mm is not None:
            samples[(ep.source, ep.policy_version, ep.block.kind)].append(mm)
    pick_errors = [
        {
            "source": source,
            "version": version,
            "kind": kind,
            "n": len(vals),
            "mean_mm": round(sum(vals) / len(vals), 3),
        }
        for (source, version, kind), vals in sorted(
            samples.items(),
            key=lambda kv: (kv[0][1], _rank(kv[0][0], SOURCES), _rank(kv[0][2], KINDS)),
        )
    ]
    return {
        "tower_levels": len(ORDER),
        "stack_rates": stack_rates,
        "steps": steps,
        "kinds": kinds,
        "attempts": attempts,
        "outcomes": outcomes,
        "causes": causes,
        "reviews": review_rows,
        "batches": batches,
        "unbatched": unbatched,
        "pick_errors": pick_errors,
    }
