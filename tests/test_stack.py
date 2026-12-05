import itertools
import math
import random
from collections import defaultdict
from dataclasses import replace
from pathlib import Path

import pytest

from robot_loop.adapters import block_file
from robot_loop.adapters.fake.world import World
from robot_loop.adapters.robot import calibration
from robot_loop.application.attempt import attempt
from robot_loop.application.stack_run import run_cycles
from robot_loop.domain import log, stack
from robot_loop.domain.judge import judge
from robot_loop.domain.learn import train
from robot_loop.domain.model import Block, BlockKind, Correction, Episode, Target
from robot_loop.domain.moves import (
    CUP_LET_GO,
    CUP_OFF,
    carry_height,
    grip_height,
    place_height,
    plan,
)
from robot_loop.domain.policy import Policy, from_json, to_json

KINDS = block_file.load()
FAKE_CALIBRATION = Path(__file__).resolve().parents[1] / "calibration/fake.json"
SPOT = Target(-200.0, 440.0)
FREE = (Target(-400.0, 280.0), Target(0.0, 280.0))
KHAKI, YELLOW = "khaki_tall_2x4", "yellow_2x4"


def brick(kind, x, y, top):
    return Block("khaki" if kind == KHAKI else "yellow", kind, x, y, 0.0, top)


LOOSE = [brick(KHAKI, -400, 280, 76.8), brick(YELLOW, 0, 280, 38.4), brick(YELLOW, 0, 600, 38.4)]


def top_of(placed):
    return [brick(placed[-1], -201, 441, stack.surface(placed, KINDS))] if placed else []


@pytest.mark.parametrize(
    ("placed", "kind", "surface"),
    [((), KHAKI, 0.0), ((KHAKI,), KHAKI, 76.8), ((KHAKI, KHAKI), YELLOW, 153.6), ((KHAKI, KHAKI, YELLOW), YELLOW, 192.0)],
)
def test_next_step_takes_the_next_kind_onto_the_tower(placed, kind, surface):
    step = stack.next_step(LOOSE + top_of(placed), placed, stack.ORDER, SPOT, KINDS)
    assert (step.block.kind, step.target.surface, step.level) == (kind, pytest.approx(surface), len(placed))
    assert (step.target.x, step.target.y) == ((-201, 441) if placed else (SPOT.x, SPOT.y))


SQUARE = BlockKind("red_cube_1", "red", (60.0, 60.0), 60.0, 0.0, 0.0, 0.0, 10.0, "", "")


@pytest.mark.parametrize(
    ("kind", "spot_angle", "seen_angle", "angle"),
    [
        (KHAKI, 0.0, 2.0, 2.0),
        (KHAKI, 90.0, -88.0, 92.0),
        (KHAKI, -90.0, 89.0, -91.0),
        ("red_cube", 0.0, 80.0, -10.0),
        ("red_cube", 90.0, 44.0, 134.0),
    ],
)
def test_a_step_aims_at_the_brick_seen_on_the_tower_turned_nearest_the_spot(kind, spot_angle, seen_angle, angle):
    """The tower's top is seen 3 mm and -2 mm off the spot; a 2x4 repeats every 180 degrees, a square every 90."""
    kinds = {**KINDS, SQUARE.name: SQUARE}
    spot = replace(SPOT, angle=spot_angle)
    under = replace(brick(KHAKI, SPOT.x + 3, SPOT.y - 2, 76.8), kind=kind, angle=seen_angle,
                    top=stack.body_height(kind, kinds))
    order = (kind, KHAKI)
    step = stack.next_step([under, brick(KHAKI, -400, 280, 76.8)], (kind,), order, spot, kinds)
    assert step.target == Target(SPOT.x + 3, SPOT.y - 2, pytest.approx(angle), stack.body_height(kind, kinds))


@pytest.mark.parametrize(
    ("seen", "placed"),
    [
        ([brick(KHAKI, -200, 440, 76.8)], (KHAKI,)),  # the only khaki left stands on the spot
        ([brick(YELLOW, 0, 280, 38.4)], ()),
        ([], stack.ORDER),
        (LOOSE + [brick(YELLOW, -200, 440, 192.0 + 6.8)], (KHAKI, KHAKI, YELLOW)),  # the top brick rests on its studs
        (LOOSE, (KHAKI, KHAKI)),  # the tower fell
        (LOOSE + [brick(KHAKI, -200, 440, 76.8)], (KHAKI, KHAKI)),  # the tower is one brick short
    ],
)
def test_next_step_is_none_when_a_block_is_missing_or_the_tower_is_not_as_placed(seen, placed):
    assert stack.next_step(seen, placed, stack.ORDER, SPOT, KINDS) is None


def test_next_unstack_takes_the_top_block_on_the_spot_to_a_clear_free_spot():
    seen = [brick(KHAKI, -400, 280, 76.8), brick(KHAKI, -200, 440, 76.8)]
    step = stack.next_unstack(seen, (KHAKI,), SPOT, FREE)
    assert ((step.block.x, step.block.y), step.target, step.level) == ((-200, 440), Target(0.0, 280.0, 0.0, 0.0), 0)
    assert stack.next_unstack(seen, (), SPOT, FREE) is None


def test_place_height_is_the_seated_top_less_the_press():
    assert place_height(Target(0, 0, surface=153.6), 38.4, press=3.0) == pytest.approx(189.0)


@pytest.mark.parametrize("task", ["stack", "unstack"])
@pytest.mark.parametrize("level", [0, 1, 2, 3])
def test_the_carried_block_clears_where_it_rests_and_where_it_goes(task, level):
    under = stack.surface(stack.ORDER[:level], KINDS)
    height = stack.body_height(stack.ORDER[level], KINDS)
    if task == "stack":
        block, target, others = brick(stack.ORDER[level], 0, 280, height), Target(-200, 440, surface=under), top_of(stack.ORDER[:level])
    else:
        block, target, others = brick(stack.ORDER[level], -200, 440, under + height), Target(0, 280), []
    carry = carry_height(block, others, target.surface, height)
    assert carry - height >= max(target.surface, block.top - height) + 25.0
    assert carry >= grip_height(block)
    moves = plan(block, target, height, Correction(), Correction(), 50, carry)
    assert [m[2] for m in moves][3:5] == [carry, carry]


def test_the_place_correction_is_recorded_on_the_episode():
    class Still:
        def look(self):
            return []

        def move(self, *_):
            return "arrived"

        def snapshot(self):
            return ""

        def state(self):
            return {}

    place = Correction(dx=1.0, press=2.0)
    ep = attempt(Still(), Policy(1, {f"{YELLOW}@3": place}), brick(YELLOW, 0, 280, 38.4), SPOT, "fake", level=3)
    assert ep.place == place
    assert log.from_line(log.to_line(ep)).place == place


def test_place_corrections_are_keyed_by_kind_and_level():
    p = Policy(1, {YELLOW: Correction(1.0), f"{YELLOW}@3": Correction(dx=2.0, press=1.5)})
    assert p.place(YELLOW, 3).press == 1.5
    assert p.place(YELLOW, 2) == Correction()
    assert from_json(to_json(p)) == p


@pytest.mark.parametrize(
    ("top", "still", "outcome"),
    [(192.0, [], "placed"), (198.8, [], "not_seated"), (153.6, [], "dropped"), (153.6, [(0, 280)], "not_lifted")],
)
def test_judge_checks_the_top_against_the_surface(top, still, outcome):
    """Seated, resting on its studs, the tower fell, and the twin below while the picked brick stayed put."""
    before = brick(YELLOW, 0, 280, 38.4)
    after = [brick(YELLOW, -202, 441, top)] + [brick(YELLOW, x, y, 38.4) for x, y in still]
    assert judge(before, Target(-200, 440, surface=153.6), after, 38.4) == outcome


def test_stack_rate_counts_runs_whose_top_level_was_placed():
    def ep(stack_id, level, outcome):
        b = brick(YELLOW, 0, 0, 38.4)
        return Episode("i", "fake", 0, "t", b, SPOT, Correction(), outcome, task="stack", level=level, stack_id=stack_id)

    eps = [ep("a", 2, "placed"), ep("a", 3, "placed"), ep("b", 0, "placed"), ep("b", 1, "dropped"), ep("", 0, "dropped")]
    assert stack.stack_rate(eps, 4) == 0.5


def stacked(outcome, landed):
    target = Target(-200, 440, surface=153.6)
    seen = [{"colour": "yellow", "kind": YELLOW, "x": target.x + landed[0], "y": target.y + landed[1],
             "angle": 0.0, "top": 192.0}]
    return Episode("i", "robot", 0, "t", brick(YELLOW, 0, 280, 38.4), target, Correction(), outcome,
                   task="stack", level=2, seen=seen)


def test_place_training_cancels_where_blocks_landed_per_kind_and_level():
    eps = [stacked("placed", (3.0 + i, -2.0)) for i in (-1, 0, 1)]
    learned = train(eps, Policy(0)).place(YELLOW, 2)
    assert (learned.dx, learned.dy) == (pytest.approx(-3.0), pytest.approx(2.0))
    assert train(eps, Policy(0)).place(YELLOW, 3) == Correction()


@pytest.mark.parametrize(("outcomes", "press"), [(["placed"] * 4, 0.0), (["not_seated", "placed", "placed"], 1.0)])
def test_place_training_presses_harder_when_blocks_sit_high(outcomes, press):
    eps = [stacked(o, (0.0, 0.0)) for o in outcomes]
    assert train(eps, Policy(0)).place(YELLOW, 2).press == press


@pytest.mark.parametrize("outcome", ["placed", "not_lifted", "dropped", "move_failed"])
def test_place_training_never_learns_from_the_brick_underneath(outcome):
    target = Target(-200, 440, surface=76.8)
    under = {"colour": "khaki", "kind": KHAKI, "x": -202.0, "y": 441.0, "angle": 0.0, "top": 76.8}
    still = {"colour": "khaki", "kind": KHAKI, "x": -400.0, "y": 280.0, "angle": 0.0, "top": 76.8}
    eps = [
        Episode("i", "robot", 0, "t", brick(KHAKI, -400, 280, 76.8), target, Correction(), outcome,
                task="stack", level=1, seen=[under, still])
        for _ in range(3)
    ]
    assert train(eps, Policy(0)).place(KHAKI, 1) == Correction()


def stack_step_moves(level, spot, at):
    height = stack.body_height(stack.ORDER[level], KINDS)
    block = brick(stack.ORDER[level], *at, height)
    target = replace(spot, surface=stack.surface(stack.ORDER[:level], KINDS))
    others = [brick(stack.ORDER[level - 1], spot.x, spot.y, target.surface)] if level else []
    return plan(block, target, height, Correction(), Correction(), 50, carry_height(block, others, target.surface, height))


@pytest.mark.parametrize("level", [1, 2, 3])
def test_the_cup_never_passes_through_the_tower_between_steps(level):
    spot, at = Target(-175, 520), (-250, 440)
    path = stack_step_moves(level - 1, spot, at)[-1:] + stack_step_moves(level, spot, at)
    top = stack.surface(stack.ORDER[:level], KINDS)
    for (x0, y0, h0, *_), (x1, y1, h1, *_) in itertools.pairwise(path):
        for i in range(101):
            f = i / 100
            x, y, h = x0 + f * (x1 - x0), y0 + f * (y1 - y0), h0 + f * (h1 - h0)
            if math.dist((x, y), (spot.x, spot.y)) <= 85:
                assert h >= top + 10, (x, y, h)


@pytest.mark.parametrize(("seen", "correction", "angle"), [(89, 3, -88), (-89, -3, 88), (45, 0, 45), (90, 0, -90)])
def test_plan_turns_the_wrist_by_half_a_turn_to_stay_within_90_degrees(seen, correction, angle):
    block = Block("khaki", KHAKI, 0, 280, seen, 76.8)
    moves = plan(block, Target(-200, 440, seen), 76.8, Correction(angle=correction), Correction(angle=correction), 50, 120)
    assert [m[4] for m in moves] == pytest.approx([angle] * len(moves))


@pytest.mark.parametrize(("seat", "pushes"), [(0.0, []), (2.0, [190.0])])
def test_plan_pushes_the_placed_brick_home_only_when_the_policy_seats(seat, pushes):
    moves = plan(brick(YELLOW, 0, 280, 38.4), Target(-200, 440, surface=153.6), 38.4, Correction(), Correction(), 50, 230, seat)
    let_go = [m[3] for m in moves].index(CUP_LET_GO)
    after = moves[let_go + 1:-1]
    assert [pytest.approx(m[2]) for m in after] == pushes and all(m[3] == CUP_OFF for m in after)


class WorldBody:
    """The pretend table without the pretend controller: every move arrives."""

    def __init__(self, world):
        self.world, self.events = world, []

    def look(self):
        self.events.append("look")
        return self.world.seen()

    def move(self, x, y, height, cup, angle):
        self.events.append((x, y, height, cup, angle))
        self.world.arrived(x, y, height, cup)
        return "arrived"

    def snapshot(self):
        return ""

    def state(self):
        return {}

    def images(self):
        return {}


@pytest.mark.parametrize(
    ("park", "last"),
    [(None, (-200, 440, 230, CUP_OFF, 0)), ((100, 190, 50, 10), (100, 190, 230, CUP_OFF, 10)),
     ((100, 190, 280, 10), (100, 190, 280, CUP_OFF, 10))],
)
def test_plan_ends_at_the_park_no_lower_than_the_carry_height(park, last):
    moves = plan(brick(YELLOW, 0, 280, 38.4), Target(-200, 440, surface=153.6), 38.4, Correction(), Correction(), 50, 230,
                 park=park)
    assert moves[-1] == last and moves[-2 if park else -1][:2] == (-200, 440)


def test_a_stack_run_parks_the_cup_before_every_look_after_a_step():
    rng = random.Random(4)
    world = World(blocks=[], rng=rng)
    cal = calibration.load(FAKE_CALIBRATION)
    world.scatter(cal.targets, rng)
    body = WorldBody(world)
    eps = run_cycles(body, Policy(0), stack.Tower(stack.ORDER, cal.stack, cal.targets, KINDS), 1, "fake",
                     lambda t: None, rng, lambda _: False, say=lambda _: None, park=cal.park)
    before_looks = [body.events[i - 1] for i, e in enumerate(body.events) if e == "look" and i > 0]
    assert len(eps) == 8 and len(before_looks) == 2 * len(eps) - 1
    assert all(m == "look" or m[:2] == cal.park[:2] for m in before_looks)


def test_stack_runs_explore_at_most_2_mm_where_a_brick_goes_onto_studs():
    rng = random.Random(4)
    world = World(blocks=[], rng=rng)
    spots = tuple(calibration.load(FAKE_CALIBRATION).targets)
    world.scatter(spots, rng)
    tower = stack.Tower(stack.ORDER, calibration.load(FAKE_CALIBRATION).stack, spots, KINDS)
    eps = run_cycles(WorldBody(world), Policy(0), tower, 3, "fake", lambda t: None, rng, lambda _: False, 10.0,
                     say=lambda _: None)
    drawn = defaultdict(float)
    for ep in eps:
        key = (ep.task, ep.level > 0)
        drawn[key] = max(drawn[key], abs(ep.correction.dx), abs(ep.correction.dy))
    assert 0.0 < drawn[("stack", True)] <= 2.0
    assert drawn[("stack", False)] > 2.0 and drawn[("unstack", True)] > 2.0
