"""Replays a real step on a scene: the same bricks, the same moves, and what the scene then shows."""

from collections.abc import Callable

from robot_loop.domain.moves import CUP_GRIP
from robot_loop.domain.replay import Step
from robot_loop.ports import Body


def replay(body: Body, step: Step, set_scene: Callable, truth: Callable, cup_tip: Callable) -> dict:
    """One step's result: each move's answer, where the cup landed at the grip, whether the brick left the table,
    and where the moved brick truly was afterwards and where the cameras saw it."""
    set_scene(list(step.bricks))
    answers, cup, lifted = [], None, False
    for move in step.moves:
        answers.append(body.move(*move))
        if move[3] == CUP_GRIP and cup is None and answers[-1] == "arrived":
            cup = [round(float(v), 2) for v in cup_tip()[:2]]
        lifted = lifted or bool(body.state().get("holding"))
    after = truth(step.brick)
    seen = next(((b.x, b.y) for b in body.look() if b.name == step.brick), None)
    return {
        "step": step.id,
        "answers": answers,
        "cup": cup,
        "lifted": lifted,
        "after": [after.x, after.y],
        "seen": list(seen) if seen else None,
    }
