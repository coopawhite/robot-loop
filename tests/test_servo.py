import math
import random

import pytest

from robot_loop.adapters import block_file
from robot_loop.adapters.fake.body import FakeBody
from robot_loop.adapters.fake.world import World
from robot_loop.application.stack_run import stack_run
from robot_loop.domain import log, stack
from robot_loop.domain.model import Block, Target
from robot_loop.domain.policy import Policy
from robot_loop.domain.servo import (
    BLIND,
    DONE,
    GIVE_UP,
    NUDGE,
    Settings,
    Sighting,
    decide,
    place_aim,
    shift,
)
from tests.test_robot import controller  # noqa: F401

S = Settings()
AIM = (0.0, 0.0)
KINDS = block_file.load()
KHAKI, YELLOW = "khaki_tall_2x4", "yellow_2x4"
SPOT = Target(-200.0, 440.0)
FREE = (Target(-400.0, 280.0), Target(0.0, 280.0), Target(-400.0, 600.0), Target(0.0, 600.0))


def at(x, y):
    return Sighting(x, y)


@pytest.mark.parametrize(
    ("cup", "nudges", "errors", "verdict", "move"),
    [
        (at(1.0, 1.0), [], [], DONE, (0.0, 0.0)),
        (at(-8.0, 6.0), [], [], NUDGE, (8.0, -6.0)),
        (at(-18.0, 0.0), [], [], NUDGE, (15.0, 0.0)),
        (at(-3.0, 0.0), [(15.0, 0.0)], [18.0], NUDGE, (3.0, 0.0)),
        (None, [], [], BLIND, (0.0, 0.0)),
        (at(-21.0, 0.0), [], [], GIVE_UP, (0.0, 0.0)),
        (at(-6.0, 0.0), [(4.0, 0.0)], [5.0], GIVE_UP, (0.0, 0.0)),
        (at(-3.0, 0.0), [(1.0, 0.0)] * 3, [9.0, 6.0, 4.0], GIVE_UP, (0.0, 0.0)),
        (at(-6.0, 0.0), [(15.0, 0.0)], [19.0], GIVE_UP, (0.0, 0.0)),
    ],
    ids=["within tolerance", "nudge", "nudge capped", "second nudge", "blind", "first error too big",
         "not improving", "out of nudges", "total over the cap"],
)
def test_the_rule_nudges_toward_the_aim_within_its_caps(cup, nudges, errors, verdict, move):
    d = decide(cup, AIM, nudges, errors, S)
    assert (d.verdict, round(d.dx, 6), round(d.dy, 6)) == (verdict, *move)


def test_the_rule_converges_on_a_cup_that_moves_as_nudged():
    cup, nudges, errors = (-12.0, 9.0), [], []
    while (d := decide(at(*cup), AIM, nudges, errors, S)).verdict == NUDGE:
        cup = (cup[0] + d.dx, cup[1] + d.dy)
        nudges.append((d.dx, d.dy))
        errors.append(d.error)
    assert d.verdict == DONE and len(nudges) == 1


def test_shift_moves_only_the_rest_of_the_stage():
    moves = [(float(i), 10.0, 50.0, 0, 30.0) for i in range(7)]
    shifted = shift(moves, 1, 3, 2.0, -1.0)
    assert shifted[1:3] == [(3.0, 9.0, 50.0, 0, 30.0), (4.0, 9.0, 50.0, 0, 30.0)]
    assert shifted[:1] + shifted[3:] == moves[:1] + moves[3:]


def test_the_place_aim_takes_off_the_block_offset_in_the_cup():
    assert place_aim((100.0, 50.0), (1.0, -0.5)) == (99.0, 50.5)
    assert place_aim((100.0, 50.0), None) == (100.0, 50.0)


def level_one(controller, servo, markers=True, base_off=(0.0, 0.0)):  # noqa: F811
    """One step that puts a yellow brick onto a khaki brick standing base_off from the stack spot."""
    rng = random.Random(4)
    base = Block("khaki", KHAKI, SPOT.x + base_off[0], SPOT.y + base_off[1], 0.0, 76.8)
    loose = Block("yellow", YELLOW, 0.0, 280.0, 0.0, 38.4)
    world = World(blocks=[base, loose], bias=(6.0, 0.0), noise_mm=0.2, rng=rng, tool_markers=markers)
    tower = stack.Tower((KHAKI, YELLOW), SPOT, FREE, KINDS)
    steps, _, _ = stack_run(
        FakeBody(world, controller), Policy(version=0), tower, "stack", (KHAKI,), "fake", lambda t: None, rng,
        say=lambda _: None, max_failures=1, servo=servo,
    )
    placed = world.blocks[1]
    return steps[0], math.dist((placed.x, placed.y), (base.x, base.y))


def test_a_camera_6_mm_off_unseats_the_brick_open_loop_and_the_loop_seats_it(controller):  # noqa: F811
    open_loop, off = level_one(controller, None)
    assert (open_loop.outcome, round(off)) == ("not_seated", 6)
    closed, off = level_one(controller, S)
    assert closed.outcome == "placed" and off < 1.5
    looks = [(lk["stage"], lk["verdict"]) for lk in closed.servo]
    assert looks == [("pick", NUDGE), ("pick", DONE), ("place", DONE)]
    assert [m.get("servo") for m in closed.moves] == [None, None, "pick", None, None, None, None, None]
    assert log.from_line(log.to_line(closed)).servo == closed.servo


@pytest.mark.parametrize("servo", [None, S])
def test_the_place_hover_aims_at_the_brick_under_it_not_the_spot(controller, servo):  # noqa: F811
    ep, off = level_one(controller, servo, base_off=(0.0, 7.0))
    assert ep.outcome == ("placed" if servo else "not_seated")
    if servo:
        assert off < 1.5 and ("place", NUDGE) in [(lk["stage"], lk["verdict"]) for lk in ep.servo]


def test_without_tool_markers_the_attempt_runs_open_loop_and_says_so(controller):  # noqa: F811
    ep, _ = level_one(controller, S, markers=False)
    assert ep.outcome == "not_seated" and len(ep.moves) == 7
    assert [(lk["stage"], lk["verdict"]) for lk in ep.servo] == [("pick", BLIND), ("place", BLIND)]
