"""The coarse VLA as the task layer: it reads the tower order from an instruction and picks each next brick from the pictures."""

from collections import Counter
from collections.abc import Callable

from robot_loop.domain import planner, stack
from robot_loop.domain.model import Block, BlockKind
from robot_loop.ports import VisionModel


def vla_order(model: VisionModel, instruction: str, kinds: dict[str, BlockKind]) -> tuple[str, ...]:
    """The tower order the model reads from the instruction; raises ValueError when it names bricks the table lacks."""
    available = dict(Counter(stack.kind_of(name) for name in kinds))
    answer = model.answer(planner.order_prompt(instruction, available), {})
    order = planner.parse_order(answer, available)
    if order is None:
        raise ValueError(f"the vla gave no tower order the bricks allow: {answer[:200]!r}")
    return order


def vla_choice(model: VisionModel, instruction: str, tower: stack.Tower, name: str = "vla", say=print) -> Callable:
    """A `choose` for `stack_run` that asks the model, recorded as `name`, for each stack step and falls back to the rule's step."""

    def choose(task: str, seen: list[Block], placed: tuple[str, ...], step, images: Callable[[], dict[str, bytes]]):
        if task != "stack" or step is None:
            return step, ""
        now = {name: body for name, body in images().items() if name.startswith("after-")}
        try:
            answer = model.answer(planner.step_prompt(instruction, seen, placed, tower.order, tower.spot), now)
        except (OSError, ValueError) as e:
            say(f"  planner: the {name} failed ({type(e).__name__}), so the rule picks")
            return step, f"planner rule: the {name} failed with {type(e).__name__}: {str(e)[:200]}"
        choice = planner.choose(answer, step, seen, tower.spot, name)
        say(f"  {choice.note}")
        return choice.step, choice.note

    return choose
