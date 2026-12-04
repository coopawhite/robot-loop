"""Labels: the first one comes with the attempt, later ones are appended, and the newest is true."""

from dataclasses import replace

from robot_loop.domain.model import Episode, Label


def first_label(ep: Episode) -> Label:
    return Label(ep.id, ep.outcome, ep.cause, ep.labelled_by, ep.ended_at or ep.time, ep.note)


def relabel(current: Label, by: str, now: str, outcome: str = "", cause: str = "", note: str = "") -> Label:
    if by == "triage-agent" and current.labelled_by == "operator":
        raise ValueError("the operator's label stands; the triage agent cannot change it")
    if now <= current.labelled_at:
        raise ValueError("a label must be later than the label it follows")
    return Label(current.episode_id, outcome or current.outcome, cause, by, now, note)


def newest(labels: list[Label]) -> dict[str, Label]:
    out: dict[str, Label] = {}
    for lb in labels:
        if lb.episode_id not in out or lb.labelled_at >= out[lb.episode_id].labelled_at:
            out[lb.episode_id] = lb
    return out


def apply(ep: Episode, label: Label | None) -> Episode:
    """The attempt as its newest label judges it."""
    if label is None:
        return ep
    return replace(ep, outcome=label.outcome, cause=label.cause, labelled_by=label.labelled_by, note=label.note)
