"""Reconstruct placement margins from saved stack episode rows."""

import json
import math
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

from robot_loop.adapters.block_file import from_dict
from robot_loop.domain.judge import PLACED_MM, SEATED_MM, judge
from robot_loop.domain.model import Block, Target
from robot_loop.domain.stack import body_height


def rate(count, total):
    if not total:
        return "0/0 (undefined)"
    fraction = count / total
    z = 1.96
    divisor = 1 + z**2 / total
    center = (fraction + z**2 / (2 * total)) / divisor
    half = (
        z
        * math.sqrt(fraction * (1 - fraction) / total + z**2 / (4 * total**2))
        / divisor
    )
    return f"{count}/{total} = {fraction:.1%} [{max(0, center - half):.1%}, {min(1, center + half):.1%}]"


def report(revision, path):
    catalog = subprocess.check_output(
        [
            "git",
            "show",
            f"{revision}:vendor/lr_mate_starter/cell_model/blocks/blocks.json",
        ]
    )
    kinds = {item["name"]: from_dict(item) for item in json.loads(catalog)["blocks"]}
    stacks = defaultdict(list)
    groups = defaultdict(list)
    mismatches = 0
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    for row in sorted(rows, key=lambda row: row["time"]):
        block = Block(**row["block"])
        target = Target(**row["target"])
        seen = [Block(**item) for item in row["seen"]]
        height = body_height(block.kind, kinds)
        outcome = judge(block, target, seen, height)
        mismatches += outcome != row["outcome"]
        margin = None
        if outcome == "placed" and row["outcome"] == "placed":
            distances = [
                (math.hypot(item.x - target.x, item.y - target.y), item)
                for item in seen
                if (item.kind, item.colour) == (block.kind, block.colour)
            ]
            horizontal, placed = min(distances, key=lambda pair: pair[0])
            vertical = abs(placed.top - (target.surface + height))
            margin = 1 - max(horizontal / PLACED_MM, vertical / SEATED_MM)
            groups[block.kind, row["level"]].append(margin)
        stacks[row["stack_id"]].append((row["outcome"], margin))

    failures = [
        (steps, index)
        for steps in stacks.values()
        for index, (outcome, _) in enumerate(steps)
        if outcome != "placed"
    ]
    eligible = [
        (steps, index)
        for steps, index in failures
        if index and steps[index - 1][1] is not None
    ]
    preceded = sum(steps[index - 1][1] < 0.2 for steps, index in eligible)
    margins = [margin for values in groups.values() for margin in values]

    print(path.name, "policy versions", sorted({row["policy_version"] for row in rows}))
    print("Judge mismatches:", rate(mismatches, len(rows)))
    print("Failed steps:", rate(len(failures), len(rows)))
    print(
        "Near misses among measured placements:",
        rate(sum(v < 0.2 for v in margins), len(margins)),
    )
    print("Failures immediately after a near miss:", rate(preceded, len(failures)))
    print(
        "Same, restricted to failures after a measurable placement:",
        rate(preceded, len(eligible)),
    )
    for (kind, level), values in sorted(groups.items()):
        print(
            f"{kind}@{level}: range {min(values):.1%} to {max(values):.1%}, "
            f"near misses {rate(sum(v < 0.2 for v in values), len(values))}"
        )


if __name__ == "__main__":
    for argument in sys.argv[1:]:
        revision, filename = argument.split(":", 1)
        report(revision, Path(filename))
