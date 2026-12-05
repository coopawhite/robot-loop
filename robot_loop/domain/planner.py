"""The coarse VLA's rules: what a vision model is asked, and how its answers become a tower order and checked steps.

The rules stay in charge: an answer that names a block the stack rules would not take falls back to the rule's step.
"""

import json
import math
import re
from collections import Counter
from dataclasses import dataclass, replace

from robot_loop.domain.model import Block, Target
from robot_loop.domain.stack import ON_SPOT_MM, Step

REASON_CHARS = 200


@dataclass(frozen=True)
class Choice:
    step: Step | None
    note: str  # recorded on the attempt, starting "planner <model>" or "planner rule"


def order_prompt(instruction: str, available: dict[str, int]) -> str:
    kinds = ", ".join(f"{kind} (x{n})" for kind, n in sorted(available.items()))
    return (
        "You plan a tower for a robot arm that stacks toy bricks.\n"
        f"Instruction: {instruction}\n"
        f"Brick kinds on the table: {kinds}.\n"
        'Answer only JSON: {"order": [kinds, bottom first]}, using only the kinds listed and no kind more often than it is on the table.'
    )


def step_prompt(instruction: str, seen: list[Block], placed: tuple[str, ...], order: tuple[str, ...], spot: Target) -> str:
    blocks = "\n".join(
        f"{i}: {b.kind} at x={b.x:.0f} y={b.y:.0f} mm, top {b.top:.0f} mm above the table" for i, b in enumerate(seen)
    )
    return (
        "You choose the next brick for a robot arm building a tower. The pictures show the table now.\n"
        f"Instruction: {instruction}\n"
        f"Tower order, bottom first: {', '.join(order)}. Placed so far: {', '.join(placed) or 'nothing'}.\n"
        f"The tower stands at x={spot.x:.0f} y={spot.y:.0f} mm.\n"
        f"Bricks the cameras see:\n{blocks}\n"
        'Answer only JSON: {"block": number of the brick to pick next, "reason": "one short sentence"}.'
    )


def answer_json(answer: str) -> dict | None:
    """The first JSON object in a model's answer, which may wrap it in prose or a code fence."""
    found = re.search(r"\{.*\}", answer, re.DOTALL)
    try:
        out = json.loads(found.group(0)) if found else None
    except json.JSONDecodeError:
        return None
    return out if isinstance(out, dict) else None


def parse_order(answer: str, available: dict[str, int]) -> tuple[str, ...] | None:
    """The tower order the answer names, or None when it is empty or asks for bricks the table doesn't hold."""
    order = (answer_json(answer) or {}).get("order")
    if not isinstance(order, list) or not order or not all(isinstance(k, str) for k in order):
        return None
    wanted = Counter(order)
    return tuple(order) if all(n <= available.get(kind, 0) for kind, n in wanted.items()) else None


def choose(answer: str, rule: Step, seen: list[Block], spot: Target, name: str) -> Choice:
    """The step for the block model `name`'s answer names when the stack rules would also take it, else the rule's own step."""
    parsed = answer_json(answer) or {}
    index, reason = parsed.get("block"), str(parsed.get("reason", ""))[:REASON_CHARS]
    if not isinstance(index, int) or isinstance(index, bool) or not 0 <= index < len(seen):
        return Choice(rule, f"planner rule: the {name} answer named no brick the cameras see")
    block = seen[index]
    loose = math.dist((block.x, block.y), (spot.x, spot.y)) > ON_SPOT_MM
    if block.kind != rule.block.kind or not loose:
        return Choice(rule, f"planner rule: the {name} chose brick {index}, a {block.kind} the tower can't take next")
    return Choice(replace(rule, block=block), f"planner {name}: brick {index}: {reason}")
