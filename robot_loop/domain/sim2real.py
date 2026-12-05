"""Turning sim renders into photoreal frames with an image model: the prompt, the cost estimate and the fidelity check.

A translated frame is worth training on only when the bricks `look` finds in it are where the render's bricks were.
"""

import math
from dataclasses import asdict, dataclass, replace

from robot_loop.domain.judge import judge
from robot_loop.domain.learn import landing_error
from robot_loop.domain.model import Block, Episode
from robot_loop.domain.perception import match
from robot_loop.domain.policy import Policy

MOVED_MM = 2.0
PICKED_MM = 32.0  # half a brick's short side
JUDGED = ("placed", "not_seated", "not_lifted", "dropped")
# US$ per million tokens, gpt-image-1.5's published rates; the 2.x price list was not public to the key.
RATES = {"text_in": 5.0, "image_in": 8.0, "image_out": 32.0}

PROMPT = """Image 1 is a low-fidelity render from our robot-cell simulator. The other images are real webcam photos of the same robot cell from the same camera.
Make image 1 photorealistic so it looks like it was taken by that real webcam: the same warm indoor light, colour cast, sensor noise and slight blur, and the real surroundings (brick floor, cables, clutter, the metal plate) where image 1 shows only flat grey.
Keep the geometry of image 1 exactly, pixel for pixel: the same camera viewpoint, zoom and framing, with the sheet's corners at the same pixels, the white A3 sheet and every black square marker on it in exactly the same place, shape and pattern, and every brick in exactly the same position, orientation and size. Do not add, remove, move or resize any brick or marker. Do not add bricks or objects on the white sheet. Take only the look of the real photos, never their layout: where the real photos show bricks or the arm in other places, follow image 1.
Colour the bricks as that webcam records them: the yellow bricks a saturated amber yellow, about RGB (209, 137, 51) on their lit tops; the tall bricks a dull, muddy olive-khaki, about RGB (115, 92, 75), much greyer than the yellow and far darker than the white sheet. Keep each brick's colour the same across its whole top and sides, without strong highlights."""

MASKED = """Image 1 is a render from our robot-cell simulator; only the transparent area of the mask may change. The other images are real webcam photos of the same robot cell from the same camera.
Repaint the transparent area so it looks like that real webcam's photo of the cell: the real metal plate, brick floor, cables, clutter and warm indoor light. Leave every opaque area, the white marker sheet and the bricks on it, exactly as it is."""


def prompt(masked: bool) -> str:
    """The edit instruction for a render, for a whole-frame edit or a masked one that changes only the surroundings."""
    return MASKED if masked else PROMPT


def cost_usd(usage: dict) -> float:
    """The estimated price of one edit from the usage the API reports."""
    i = usage.get("input_tokens_details") or {}
    o = usage.get("output_tokens_details") or {}
    image_out = o.get("image_tokens", usage.get("output_tokens", 0))
    return (
        i.get("text_tokens", 0) * RATES["text_in"]
        + i.get("image_tokens", 0) * RATES["image_in"]
        + image_out * RATES["image_out"]
    ) / 1e6


@dataclass(frozen=True)
class Fidelity:
    shifts: tuple[float, ...]  # mm each brick seen in both moved, matched by kind
    lost: int  # seen in the render, not in the translation
    added: int  # seen in the translation, not in the render

    @property
    def moved(self) -> int:
        return sum(s > MOVED_MM for s in self.shifts)


def fidelity(
    render: list[Block], translated: list[Block], radius_mm: float = 40.0
) -> Fidelity:
    """How the bricks seen in a translated frame differ from those seen in its render."""
    sightings, extra = match(render, translated, radius_mm)
    return Fidelity(
        tuple(
            round(math.dist((s.truth.x, s.truth.y), (s.seen.x, s.seen.y)), 2)
            for s in sightings
            if s.seen
        ),
        sum(s.seen is None for s in sightings),
        len(extra),
    )


def relabel(
    ep: Episode, before: list[Block], after: list[Block], height: float, batch_id: str
) -> Episode | None:
    """The attempt as other frames show it: the picked brick and what was seen afterwards come from their looks, the truth stays.

    None when the before look has no brick of the picked kind within half a brick of where the attempt saw it."""
    same = [b for b in before if b.kind == ep.block.kind]
    block = min(
        same,
        key=lambda b: math.dist((b.x, b.y), (ep.block.x, ep.block.y)),
        default=None,
    )
    if (
        block is None
        or math.dist((block.x, block.y), (ep.block.x, ep.block.y)) > PICKED_MM
    ):
        return None
    outcome = (
        judge(block, ep.target, after, height) if ep.outcome in JUDGED else ep.outcome
    )
    return replace(
        ep,
        block=block,
        seen=[asdict(b) for b in after],
        outcome=outcome,
        cause="",
        labelled_by="judge",
        batch_id=batch_id,
    )


def real_labels(ep: Episode) -> tuple[tuple[float, float], tuple[float, float]] | None:
    """The pick and place corrections a landed stack step shows were right, from where its brick landed; None for other steps.

    The brick keeps its place under the cup while carried, turning with the wrist, so where it landed shows where the cup gripped it."""
    error = landing_error(ep)
    if error is None:
        return None
    to = [m["to"] for m in ep.moves]
    grip = next((i for i, m in enumerate(to) if m[3] == 1), None)
    drop = next((m for m in to[grip or 0 :] if m[3] != 1), None)
    if grip is None or drop is None:
        return None
    pick = to[grip]
    turn = math.radians(pick[4] - drop[4])
    lx, ly = ep.target.x + error[0] - drop[0], ep.target.y + error[1] - drop[1]
    ox, oy = (
        lx * math.cos(turn) - ly * math.sin(turn),
        lx * math.sin(turn) + ly * math.cos(turn),
    )
    return (pick[0] + ox - ep.block.x, pick[1] + oy - ep.block.y), (
        ep.place.dx - error[0],
        ep.place.dy - error[1],
    )


@dataclass(frozen=True)
class Check:
    key: str  # a kind for picks, kind@level for places
    steps: int
    toward: int  # steps where the policy's correction lands nearer the right one than no correction does
    residual_mm: float  # mean distance from the policy's correction to the right one


def real_check(episodes: list[Episode], policy: Policy) -> list[Check]:
    """How close a policy's pick and place corrections come to the ones each landed real stack step shows were right."""
    gaps: dict[str, list[tuple[float, float]]] = {}
    for ep in episodes:
        labels = real_labels(ep)
        if labels is None:
            continue
        pick, place = labels
        c, p = policy.correction(ep.block), policy.place(ep.block.kind, ep.level)
        for key, (dx, dy), right in (
            (ep.block.kind, (c.dx, c.dy), pick),
            (f"{ep.block.kind}@{ep.level}", (p.dx, p.dy), place),
        ):
            gaps.setdefault(key, []).append(
                (math.dist((dx, dy), right), math.hypot(*right))
            )
    return [
        Check(
            k, len(g), sum(a < b for a, b in g), round(sum(a for a, _ in g) / len(g), 2)
        )
        for k, g in sorted(gaps.items())
    ]
