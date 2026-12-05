"""Independent terminal measurements for the sorting and reach teaching fixtures."""

from dataclasses import replace

from robot_loop.domain.model import Block
from robot_loop.domain.sorting import ZONES, sort_verdict


def score_sort(goal, evidence, kinds):
    for source in ("world", "seen"):
        blocks = [Block(**b) for b in evidence[source]]
        if goal == 1:
            blocks = [
                replace(b, x=ZONES["yellow"].x + ZONES["khaki"].x - b.x) for b in blocks
            ]
        verdict = sort_verdict(blocks, kinds)
        if verdict != "sorted":
            return verdict
    return "complete" if evidence["released"] else "still_held"


def score_reach(goal, evidence):
    last = evidence["trace"][-3:]
    if len(last) == 3 and all(
        abs(x - goal) <= 2 and abs(v) <= 1 for x, v, _, _ in last
    ):
        return "complete"
    return "hold_unverified" if len(evidence["trace"]) < 30 else "deadline"
