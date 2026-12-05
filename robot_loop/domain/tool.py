"""The cup on the tool: where to send the flange so that the cup tip lands on a target."""

import math


def flange_for(x: float, y: float, angle: float, cup: tuple[float, float]) -> tuple[float, float]:
    """The flange x and y that put the cup tip at x and y, with `cup` its offset in WORLD mm at angle 0, turning with angle."""
    a = math.radians(angle)
    cx, cy = cup
    return x - (math.cos(a) * cx - math.sin(a) * cy), y - (math.sin(a) * cx + math.cos(a) * cy)
