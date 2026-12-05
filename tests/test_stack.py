import pytest

from robot_loop.adapters import block_file
from robot_loop.domain import stack
from robot_loop.domain.judge import judge
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import carry_height, place_height, plan
from robot_loop.domain.policy import Policy, from_json, to_json

KINDS = block_file.load()
SPOT = Target(-200.0, 440.0)
FREE = (Target(-400.0, 280.0), Target(0.0, 280.0))
KHAKI, WHITE = "khaki_tall_2x4", "off_white_2x4"


def brick(kind, x, y, top):
    return Block("khaki" if kind == KHAKI else "off_white", kind, x, y, 0.0, top)


@pytest.mark.parametrize(
    ("placed", "kind", "surface"),
    [((), KHAKI, 0.0), ((KHAKI,), KHAKI, 76.8), ((KHAKI, KHAKI), WHITE, 153.6), ((KHAKI, KHAKI, WHITE), WHITE, 192.0)],
)
def test_next_step_takes_the_next_kind_onto_the_tower(placed, kind, surface):
    seen = [brick(KHAKI, -400, 280, 76.8), brick(WHITE, 0, 280, 38.4), brick(WHITE, 0, 600, 38.4)]
    step = stack.next_step(seen, placed, stack.ORDER, SPOT, KINDS)
    assert (step.block.kind, step.target.surface, step.level) == (kind, pytest.approx(surface), len(placed))
    assert (step.target.x, step.target.y) == (SPOT.x, SPOT.y)


@pytest.mark.parametrize(
    ("seen", "placed"),
    [
        ([brick(KHAKI, -200, 440, 76.8)], (KHAKI,)),  # the only khaki left stands on the spot
        ([brick(WHITE, 0, 280, 38.4)], ()),
        ([], stack.ORDER),
    ],
)
def test_next_step_is_none_when_the_block_is_not_seen_or_all_are_placed(seen, placed):
    assert stack.next_step(seen, placed, stack.ORDER, SPOT, KINDS) is None


def test_next_unstack_takes_the_top_block_to_a_clear_free_spot():
    seen = [brick(WHITE, -200, 440, 192.0), brick(KHAKI, -400, 280, 76.8)]
    step = stack.next_unstack(seen, (KHAKI, KHAKI, WHITE), FREE)
    assert (step.block.top, step.target, step.level) == (192.0, Target(0.0, 280.0, 0.0, 0.0), 2)
    assert stack.next_unstack(seen, (), FREE) is None


def test_place_height_is_the_seated_top_less_the_press():
    assert place_height(Target(0, 0, surface=153.6), 38.4, press=3.0) == pytest.approx(189.0)


def test_carry_clears_the_tallest_other_block_with_the_held_one():
    others = [brick(KHAKI, 0, 0, 153.6), brick(WHITE, 0, 0, 38.4)]
    assert carry_height(others, 0.0, 38.4) == pytest.approx(153.6 + 38.4 + 25.0)
    moves = plan(brick(WHITE, 0, 280, 38.4), Target(-200, 440, surface=153.6), 38.4, Correction(), Correction(), 50, 217.0)
    assert [m[2] for m in moves][2:4] == [217.0, 217.0]


def test_place_corrections_are_keyed_by_kind_and_level():
    p = Policy(1, {WHITE: Correction(1.0), f"{WHITE}@3": Correction(dx=2.0, press=1.5)})
    assert p.place(WHITE, 3).press == 1.5
    assert p.place(WHITE, 2) == Correction()
    assert from_json(to_json(p)) == p


@pytest.mark.parametrize(
    ("top", "outcome"),
    [(192.0, "placed"), (192.0 + 6.8, "not_seated"), (153.6, "dropped")],  # seated, resting on studs, tower fell
)
def test_judge_checks_the_top_against_the_surface(top, outcome):
    before = brick(WHITE, 0, 280, 38.4)
    after = [brick(WHITE, -202, 441, top)]
    assert judge(before, Target(-200, 440, surface=153.6), after, 38.4) == outcome


def test_stack_rate_counts_runs_whose_top_level_was_placed():
    def ep(stack_id, level, outcome):
        b = brick(WHITE, 0, 0, 38.4)
        return Episode("i", "fake", 0, "t", b, SPOT, Correction(), outcome, level=level, stack_id=stack_id)

    eps = [ep("a", 2, "placed"), ep("a", 3, "placed"), ep("b", 0, "placed"), ep("b", 1, "dropped")]
    assert stack.stack_rate(eps, 4) == 0.5
