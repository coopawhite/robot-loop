"""The cup on the tool: where to send the flange so that the cup tip lands on a target, and how far the real cup may sit from its measured offset."""

import math
import random

CUP_OFFSET_SIGMA_MM = 0.5  # how closely the fits on #58 agree on the cup's offset, per axis


def turned(cup: tuple[float, float], angle: float) -> tuple[float, float]:
    """The cup tip's offset from the flange axis at the arm's angle in degrees, from its offset at angle 0: it turns with the wrist."""
    a = math.radians(angle)
    return math.cos(a) * cup[0] - math.sin(a) * cup[1], math.sin(a) * cup[0] + math.cos(a) * cup[1]


def flange_for(x: float, y: float, angle: float, cup: tuple[float, float]) -> tuple[float, float]:
    """The flange x and y that put the cup tip at x and y, with `cup` its offset in WORLD mm at angle 0, turning with angle."""
    cx, cy = turned(cup, angle)
    return x - cx, y - cy


def real_cup(rng: random.Random, measured: tuple[float, float]) -> tuple[float, float]:
    """Where a cup measured at `measured` may really sit from the flange axis, within the measurement's uncertainty."""
    return tuple(v + rng.gauss(0, CUP_OFFSET_SIGMA_MM) for v in measured)
