"""Turning sim renders into photoreal frames with an image model: the prompt, the cost estimate and the fidelity check.

A translated frame is worth training on only when the bricks `look` finds in it are where the render's bricks were.
"""

import math
from dataclasses import dataclass

from robot_loop.domain.model import Block
from robot_loop.domain.perception import match

MOVED_MM = 2.0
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
