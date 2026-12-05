"""How far what the cameras report is from where the blocks really are, per block kind."""

import math
from dataclasses import dataclass

from robot_loop.domain.model import Block


@dataclass(frozen=True)
class Sighting:
    truth: Block
    seen: Block | None  # None when the cameras missed it


@dataclass(frozen=True)
class Errors:
    kind: str
    found: int
    missed: int
    extra: int  # reports with no true block of the kind near them
    bias: tuple[float, float]  # mean seen minus true x and y, mm
    xy_rms: float
    xy_max: float
    top_max: float
    angle_max: float  # degrees, with a brick's 180-degree symmetry folded out


def angle_gap(a: float, b: float) -> float:
    d = (a - b) % 180.0
    return min(d, 180.0 - d)


def match(
    truth: list[Block], seen: list[Block], radius_mm: float
) -> tuple[list[Sighting], list[Block]]:
    """Pairs each true block with the nearest unclaimed report of its kind within radius_mm, closest pairs first."""
    pairs = sorted(
        (math.dist((t.x, t.y), (s.x, s.y)), i, j)
        for i, t in enumerate(truth)
        for j, s in enumerate(seen)
        if t.kind == s.kind and math.dist((t.x, t.y), (s.x, s.y)) <= radius_mm
    )
    found: dict[int, int] = {}
    for _, i, j in pairs:
        if i not in found and j not in found.values():
            found[i] = j
    sightings = [
        Sighting(t, seen[found[i]] if i in found else None) for i, t in enumerate(truth)
    ]
    return sightings, [s for j, s in enumerate(seen) if j not in found.values()]


def summarise(sightings: list[Sighting], extras: list[Block]) -> list[Errors]:
    out = []
    for kind in sorted({s.truth.kind for s in sightings} | {e.kind for e in extras}):
        hits = [s for s in sightings if s.truth.kind == kind and s.seen is not None]
        dx = [s.seen.x - s.truth.x for s in hits]
        dy = [s.seen.y - s.truth.y for s in hits]
        xy = [math.hypot(a, b) for a, b in zip(dx, dy)]
        out.append(
            Errors(
                kind=kind,
                found=len(hits),
                missed=sum(
                    1 for s in sightings if s.truth.kind == kind and s.seen is None
                ),
                extra=sum(1 for e in extras if e.kind == kind),
                bias=(sum(dx) / len(hits), sum(dy) / len(hits)) if hits else (0.0, 0.0),
                xy_rms=math.sqrt(sum(e * e for e in xy) / len(xy)) if xy else 0.0,
                xy_max=max(xy, default=0.0),
                top_max=max((abs(s.seen.top - s.truth.top) for s in hits), default=0.0),
                angle_max=max(
                    (angle_gap(s.seen.angle, s.truth.angle) for s in hits), default=0.0
                ),
            )
        )
    return out


@dataclass(frozen=True)
class Noise:
    """How one kind's reported place strays from the truth: a fixed bias, per-axis scatter, and how often it goes unseen."""

    bias: tuple[float, float] = (0.0, 0.0)
    sigma: float = 0.0
    miss: float = 0.0


def noise_of(e: Errors) -> Noise:
    """The noise that would give these errors: the scatter is what the rms leaves after the bias, split over x and y."""
    spread = max(0.0, e.xy_rms**2 - e.bias[0] ** 2 - e.bias[1] ** 2)
    seen = e.found + e.missed
    return Noise(e.bias, math.sqrt(spread / 2), e.missed / seen if seen else 0.0)


def to_dict(noise: dict[str, Noise]) -> dict:
    return {k: {"bias_mm": list(n.bias), "sigma_mm": n.sigma, "miss": n.miss} for k, n in sorted(noise.items())}


def from_dict(d: dict) -> dict[str, Noise]:
    return {k: Noise(tuple(v["bias_mm"]), v["sigma_mm"], v["miss"]) for k, v in d.items()}
