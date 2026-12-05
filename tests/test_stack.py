import pytest

from robot_loop.adapters import block_file
from robot_loop.application.attempt import attempt
from robot_loop.domain import log, stack
from robot_loop.domain.judge import judge
from robot_loop.domain.learn import train
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import carry_height, grip_height, place_height, plan
from robot_loop.domain.policy import Policy, from_json, to_json

KINDS = block_file.load()
SPOT = Target(-200.0, 440.0)
FREE = (Target(-400.0, 280.0), Target(0.0, 280.0))
KHAKI, WHITE = "khaki_tall_2x4", "off_white_2x4"


def brick(kind, x, y, top):
    return Block("khaki" if kind == KHAKI else "off_white", kind, x, y, 0.0, top)


LOOSE = [brick(KHAKI, -400, 280, 76.8), brick(WHITE, 0, 280, 38.4), brick(WHITE, 0, 600, 38.4)]


def top_of(placed):
    return [brick(placed[-1], -201, 441, stack.surface(placed, KINDS))] if placed else []


@pytest.mark.parametrize(
    ("placed", "kind", "surface"),
    [((), KHAKI, 0.0), ((KHAKI,), KHAKI, 76.8), ((KHAKI, KHAKI), WHITE, 153.6), ((KHAKI, KHAKI, WHITE), WHITE, 192.0)],
)
def test_next_step_takes_the_next_kind_onto_the_tower(placed, kind, surface):
    step = stack.next_step(LOOSE + top_of(placed), placed, stack.ORDER, SPOT, KINDS)
    assert (step.block.kind, step.target.surface, step.level) == (kind, pytest.approx(surface), len(placed))
    assert (step.target.x, step.target.y) == (SPOT.x, SPOT.y)


@pytest.mark.parametrize(
    ("seen", "placed"),
    [
        ([brick(KHAKI, -200, 440, 76.8)], (KHAKI,)),  # the only khaki left stands on the spot
        ([brick(WHITE, 0, 280, 38.4)], ()),
        ([], stack.ORDER),
        (LOOSE + [brick(WHITE, -200, 440, 192.0 + 6.8)], (KHAKI, KHAKI, WHITE)),  # the top brick rests on its studs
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
    assert [m[2] for m in moves][2:4] == [carry, carry]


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
    ep = attempt(Still(), Policy(1, {f"{WHITE}@3": place}), brick(WHITE, 0, 280, 38.4), SPOT, "fake", level=3)
    assert ep.place == place
    assert log.from_line(log.to_line(ep)).place == place


def test_place_corrections_are_keyed_by_kind_and_level():
    p = Policy(1, {WHITE: Correction(1.0), f"{WHITE}@3": Correction(dx=2.0, press=1.5)})
    assert p.place(WHITE, 3).press == 1.5
    assert p.place(WHITE, 2) == Correction()
    assert from_json(to_json(p)) == p


@pytest.mark.parametrize(
    ("top", "still", "outcome"),
    [(192.0, [], "placed"), (198.8, [], "not_seated"), (153.6, [], "dropped"), (153.6, [(0, 280)], "not_lifted")],
)
def test_judge_checks_the_top_against_the_surface(top, still, outcome):
    """Seated, resting on its studs, the tower fell, and the twin below while the picked brick stayed put."""
    before = brick(WHITE, 0, 280, 38.4)
    after = [brick(WHITE, -202, 441, top)] + [brick(WHITE, x, y, 38.4) for x, y in still]
    assert judge(before, Target(-200, 440, surface=153.6), after, 38.4) == outcome


def test_stack_rate_counts_runs_whose_top_level_was_placed():
    def ep(stack_id, level, outcome):
        b = brick(WHITE, 0, 0, 38.4)
        return Episode("i", "fake", 0, "t", b, SPOT, Correction(), outcome, level=level, stack_id=stack_id)

    eps = [ep("a", 2, "placed"), ep("a", 3, "placed"), ep("b", 0, "placed"), ep("b", 1, "dropped")]
    assert stack.stack_rate(eps, 4) == 0.5


def stacked(outcome, landed):
    target = Target(-200, 440, surface=153.6)
    seen = [{"colour": "off_white", "kind": WHITE, "x": target.x + landed[0], "y": target.y + landed[1],
             "angle": 0.0, "top": 192.0}]
    return Episode("i", "robot", 0, "t", brick(WHITE, 0, 280, 38.4), target, Correction(), outcome,
                   level=2, seen=seen)


def test_place_training_cancels_where_blocks_landed_per_kind_and_level():
    eps = [stacked("placed", (3.0 + i, -2.0)) for i in (-1, 0, 1)]
    learned = train(eps, Policy(0)).place(WHITE, 2)
    assert (learned.dx, learned.dy) == (pytest.approx(-3.0), pytest.approx(2.0))
    assert train(eps, Policy(0)).place(WHITE, 3) == Correction()


@pytest.mark.parametrize(("outcomes", "press"), [(["placed"] * 4, 0.0), (["not_seated", "placed", "placed"], 1.0)])
def test_place_training_presses_harder_when_blocks_sit_high(outcomes, press):
    eps = [stacked(o, (0.0, 0.0)) for o in outcomes]
    assert train(eps, Policy(0)).place(WHITE, 2).press == press
