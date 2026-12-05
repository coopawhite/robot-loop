import random

import pytest

from robot_loop.adapters.fake.body import FakeBody
from robot_loop.adapters.fake.world import World, random_block
from robot_loop.application.attempt import attempt
from robot_loop.domain.model import Target
from robot_loop.domain.moves import CUP_OFF
from robot_loop.domain.policy import Policy
from sim.grip_check import InjectGripFault


@pytest.mark.parametrize(
    "mode,fault,outcome,intercept",
    [
        ("off", "seal", "not_lifted", None),
        ("off", "lift", "not_lifted", None),
        ("signal", "clean", "placed", None),
        ("vision", "clean", "placed", None),
        ("signal", "seal", "not_lifted", "missed_grasp"),
        ("signal", "lift", "dropped", "dropped"),
        ("vision", "seal", "dropped", "dropped"),
        ("vision", "lift", "dropped", "dropped"),
    ],
)
def test_grip_check_stops_empty_carry_and_retracts(monkeypatch, mode, fault, outcome, intercept):
    rng = random.Random(9271)
    world = World([], bias=(0, 0), rng=rng)
    world.blocks.append(random_block(rng, world.kinds))
    body = FakeBody(world)
    monkeypatch.setattr(body.bot, "move_to", lambda *args, **kwargs: "arrived")
    body = InjectGripFault(body, fault)
    target = Target(-200, 590)
    episode = attempt(body, Policy(version=0), body.look()[0], target, "fake", grip_check=mode)
    assert episode.outcome == outcome
    assert [move["grip_check"] for move in episode.moves if "grip_check" in move] == (
        [intercept] if intercept else []
    )
    assert body.empty_carry == (fault != "clean" and mode == "off")
    if intercept:
        assert episode.moves[-1]["to"][3] == CUP_OFF
        assert episode.moves[-1]["to"][:2] == episode.moves[2]["to"][:2]
