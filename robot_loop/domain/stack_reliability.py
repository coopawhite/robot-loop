"""Checkpoint evidence for stacking attempts."""

from robot_loop.domain.model import Episode
from robot_loop.domain.moves import CUP_GRIP, CUP_LET_GO

STAGES = ("pick", "carry", "place", "seat")


def stage_progress(ep: Episode) -> tuple[int, bool]:
    """Number of observed consecutive passes and whether the next stage failed."""
    motions = [move for move in ep.moves if len(move.get("to", ())) == 5]
    grips = [move for move in motions if move["to"][3] == CUP_GRIP][1:3]
    for stage, move in enumerate(grips):
        held = (move.get("state") or {}).get("holding")
        if move.get("answer") != "arrived" or type(held) is not bool:
            return stage, False
        if not held:
            return stage, True
    if len(grips) < 2:
        return len(grips), False
    release = next((move for move in motions if move["to"][3] == CUP_LET_GO), {})
    if (
        release.get("answer") != "arrived"
        or (release.get("state") or {}).get("holding") is not False
    ):
        return 2, False
    if ep.outcome in ("placed", "not_seated"):
        return (4, False) if ep.reward else (3, True)
    return 2, ep.outcome == "dropped"


def stage_counts(
    steps: list[list[Episode]], retries: bool
) -> dict[str, tuple[int, int, int]]:
    """Count pass, known fail and unknown per reached checkpoint."""
    progress = []
    for attempts in steps:
        selected = attempts if retries else attempts[:1]
        progress.append(
            max(
                (stage_progress(ep) for ep in selected),
                key=lambda p: (p[0], not p[1]),
                default=(0, False),
            )
        )
    return {
        name: (
            sum(passed > i for passed, _ in progress),
            sum(passed == i and failed for passed, failed in progress),
            sum(passed == i and not failed for passed, failed in progress),
        )
        for i, name in enumerate(STAGES)
    }
