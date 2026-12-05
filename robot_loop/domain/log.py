"""Episodes and labels as JSON lines, and back."""

import json
from dataclasses import asdict

from robot_loop.domain.model import Block, Correction, Episode, Label, Target


def to_line(ep: Episode) -> str:
    row = asdict(ep)
    if not ep.retry_of:
        del row["retry_of"], row["recovery"]
    return json.dumps(row, sort_keys=True)


def from_line(line: str) -> Episode:
    d = json.loads(line)
    return Episode(
        **{
            **d,
            "block": Block(**d["block"]),
            "target": Target(**d["target"]),
            "correction": Correction(**d["correction"]),
            "place": Correction(**d.get("place", {})),
        }
    )


def label_to_line(label: Label) -> str:
    return json.dumps(asdict(label), sort_keys=True)


def label_from_line(line: str) -> Label:
    return Label(**json.loads(line))
