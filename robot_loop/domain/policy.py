"""The policy file: a pick correction per block kind, and a place correction per kind and level."""

import json
from dataclasses import dataclass, field

from robot_loop.domain.model import Block, Correction


@dataclass(frozen=True)
class Policy:
    version: int
    corrections: dict[str, Correction] = field(default_factory=dict)
    default: Correction = field(default_factory=Correction)
    hover_mm: float = 50.0
    seat_mm: float = 0.0  # how far below the let-go height the empty cup pushes a placed block; 0 sends no push
    trained_on: tuple[str, ...] = ()

    def correction(self, block: Block) -> Correction:
        return self.corrections.get(block.kind, self.default)

    def place(self, kind: str, level: int) -> Correction:
        return self.corrections.get(f"{kind}@{level}", self.default)


def to_json(policy: Policy) -> str:
    c = lambda k: {
        "dx": round(k.dx, 2),
        "dy": round(k.dy, 2),
        "angle": round(k.angle, 2),
        "press": round(k.press, 2),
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
    )

