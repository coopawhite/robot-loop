"""Exercise the opt-in empty-scene read at the stack planner boundary."""

import random
from unittest.mock import Mock

import pytest

from robot_loop.adapters import block_file
from robot_loop.application.stack_run import run_cycles
from robot_loop.domain import stack
from robot_loop.domain.model import Block, Target
from robot_loop.domain.policy import Policy
from robot_loop.ports import Body, NoSheet


@pytest.mark.parametrize(
    "enabled, holding, fresh, looks, expected",
    [
        (False, False, "valid", 1, "the tower or the next block"),
        (True, False, "valid", 2, "blocked by guard"),
        (True, False, "empty", 2, "the tower or the next block"),
        (True, False, "mismatch", 2, "the tower or the next block"),
        (True, True, "valid", 1, "tool state is unsafe or unknown"),
        (True, None, "valid", 1, "tool state is unsafe or unknown"),
        (True, False, "camera lost", 2, "camera lost"),
        (True, False, "cancel", 1, "cancelled"),
    ],
)
def test_reread_stops_at_planner_and_guard(enabled, holding, fresh, looks, expected):
    class Cancelled(Exception):
        pass

    kind = stack.ORDER[0]
    spot, free = Target(-325, 333), Target(-54, 333)
    tower = stack.Tower((kind,), spot, (free,), block_file.load())
    body = Mock(spec=Body)
    valid = Block("khaki", kind, free.x, free.y, 0, 76.8)
    body.look.side_effect = [
        [],
        {
            "valid": [valid],
            "empty": [],
            "mismatch": [Block("khaki", kind, spot.x, spot.y, 0, valid.top)],
            "camera lost": NoSheet("camera lost"),
            "cancel": [valid],
        }[fresh],
    ]
    body.state.return_value = {} if holding is None else {"holding": holding}
    guard = Mock(return_value="blocked by guard")
    pauses = []

    def cancelled():
        if fresh == "cancel" and body.look.called:
            raise Cancelled("cancelled")

    try:
        run_cycles(
            body,
            Policy(0),
            tower,
            1,
            "fake",
            Mock(),
            random.Random(1),
            lambda reason: pauses.append(reason) or False,
            check=guard,
            cancelled=cancelled,
            reobserve_empty=enabled,
        )
    except (NoSheet, Cancelled) as exc:
        pauses.append(str(exc))

    assert len(pauses) == 1 and pauses[0].startswith(expected)
    assert body.look.call_count == looks
    assert guard.call_count == (expected == "blocked by guard")
    body.move.assert_not_called()
