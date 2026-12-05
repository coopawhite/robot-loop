"""The policy file: a pick correction per block kind, which may change with where the block is seen, and a place correction per kind and level.

A slope keyed `*` is the camera correction shared across kinds. It applies to kinds listed in `shared`, and to a kind with no correction of its own, which then uses the correction keyed `*`.
"""

import json
from dataclasses import dataclass, field, replace

from robot_loop.domain.model import Block, Correction

SHARED = "*"  # the camera correction every block kind shares


@dataclass(frozen=True)
class Slope:
    """How a pick correction's dx and dy change per millimetre the block is seen away from `at`."""

    at: tuple[float, float]
    dx: tuple[float, float]  # per mm of x, per mm of y
    dy: tuple[float, float]


@dataclass(frozen=True)
class Policy:
    version: int
    corrections: dict[str, Correction] = field(default_factory=dict)
    default: Correction = field(default_factory=Correction)
    hover_mm: float = 50.0
    seat_mm: float = 0.0  # how far below the let-go height the empty cup pushes a placed block; 0 sends no push
    trained_on: tuple[str, ...] = ()
    slopes: dict[str, Slope] = field(default_factory=dict)
    shared: tuple[str, ...] = ()  # kinds whose correction is the residual on the shared slope
    place_frame: str = "world"  # "brick": place dx and dy turn with the wrist between the pick and the place

    def correction(self, block: Block) -> Correction:
        own = block.kind in self.corrections
        c = self.corrections[block.kind] if own else self.corrections.get(SHARED, self.default)
        s = self.slopes.get(block.kind)
        if s is None and (block.kind in self.shared or not own):
            s = self.slopes.get(SHARED)
        if s is None:
            return c
        x, y = block.x - s.at[0], block.y - s.at[1]
        return replace(c, dx=c.dx + s.dx[0] * x + s.dx[1] * y, dy=c.dy + s.dy[0] * x + s.dy[1] * y)

    def place(self, kind: str, level: int) -> Correction:
        return self.corrections.get(f"{kind}@{level}", self.default)


def to_json(policy: Policy) -> str:
    c = lambda k: {
        "dx": round(k.dx, 2),
        "dy": round(k.dy, 2),
        "angle": round(k.angle, 2),
        "press": round(k.press, 2),
    }
    s = lambda k: {
        "at": [round(v, 1) for v in k.at],
        "dx": [round(v, 4) for v in k.dx],
        "dy": [round(v, 4) for v in k.dy],
    }
    return (
        json.dumps(
            {
                "version": policy.version,
                "trained_on": list(policy.trained_on),
                "hover_mm": policy.hover_mm,
                "seat_mm": policy.seat_mm,
                "default": c(policy.default),
                "corrections": {
                    kind: c(k) for kind, k in sorted(policy.corrections.items())
                },
                "slopes": {kind: s(k) for kind, k in sorted(policy.slopes.items())},
                "shared": list(policy.shared),
                "place_frame": policy.place_frame,
            },
            indent=2,
        )
        + "\n"
    )


def from_json(text: str) -> Policy:
    d = json.loads(text)
    return Policy(
        version=d["version"],
        corrections={kind: Correction(**k) for kind, k in d["corrections"].items()},
        default=Correction(**d["default"]),
        hover_mm=d["hover_mm"],
        seat_mm=d.get("seat_mm", 0.0),
        trained_on=tuple(d["trained_on"]),
        shared=tuple(d.get("shared", ())),
        place_frame=d.get("place_frame", "world"),
        slopes={
            kind: Slope(tuple(k["at"]), tuple(k["dx"]), tuple(k["dy"]))
            for kind, k in d.get("slopes", {}).items()
        },
    )
