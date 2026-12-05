import math
import random

import pytest

from robot_loop.adapters import block_file
from robot_loop.domain import cell, reset, stack
from robot_loop.domain.model import Block, Target

KINDS = block_file.load()
SPOT = Target(-325.0, 333.0)
SHEET = ((-420.0, 150.0), (0.0, 150.0), (0.0, 447.0), (-420.0, 447.0))
TOWER = stack.Tower(stack.ORDER, SPOT, (Target(-54.0, 333.0), Target(-189.5, 250.0, 90.0)), KINDS, sheet=SHEET)
AREA = reset.Area(SHEET, (-510.0, 160.0), (150.0, reset.PLACE_MAX_Y_MM))


def khaki(x, y, top=76.8, angle=0.0):
    return Block("khaki", "khaki_tall_2x4", x, y, angle, top)


def yellow(x, y, top=38.4, angle=0.0):
    return Block("yellow", "yellow_2x4", x, y, angle, top)


@pytest.mark.parametrize(
    "seen, moved",
    [
        ([khaki(-325, 333), yellow(-325, 333, top=115.2), khaki(-60, 250)], ["yellow", "khaki"]),  # part tower, top first
        ([khaki(-60, 250), yellow(-60, 300)], ["khaki"]),  # too close: the taller one moves
        ([khaki(-150, 250, top=115.2)], ["khaki"]),  # a brick resting on another away from the spot
        ([khaki(-60, 250), yellow(-200, 250)], []),
    ],
)
def test_out_of_place_lists_the_bricks_a_reset_moves_highest_first(seen, moved):
    assert [b.colour for b in reset.out_of_place(seen, TOWER)] == moved


@pytest.mark.parametrize(
    "a, b, ok",
    [
        ((0, 0, 0, 128, 64), (150, 0, 0, 128, 64), True),
        ((0, 0, 0, 128, 64), (140, 0, 0, 128, 64), False),
        ((0, 0, 90, 128, 64), (90, 0, 90, 128, 64), True),
        ((0, 0, 0, 128, 64), (40, 70, 0, 128, 64), False),  # 80 mm apart and still overlapping
        ((0, 0, 0, 128, 64), (0, 0, 45, 128, 64), False),
    ],
)
def test_apart_checks_footprints_with_a_gap(a, b, ok):
    assert reset.apart(a, b, reset.GAP_MM) is ok


def test_reset_places_are_clear_inside_the_sheet_below_the_handrail_and_vary_with_the_seed():
    others = [khaki(-60, 250), yellow(-200, 380)]
    places = [reset.place(khaki(-325, 333), others, TOWER, AREA, random.Random(seed)) for seed in range(20)]
    assert all(p is not None for p in places)
    assert len({(p.x, p.y) for p in places}) == 20
    for p in places:
        assert p.y <= reset.PLACE_MAX_Y_MM and cell.inside(p.x, p.y, SHEET)
        assert all(math.dist((p.x, p.y), (o.x, o.y)) >= stack.CLEAR_MM for o in [*others, SPOT])
        assert reset.clear(p.x, p.y, p.angle, "khaki_tall_2x4", others, TOWER, AREA)


@pytest.mark.parametrize("others, found", [([], True), ([khaki(-54, 333)], False)])
def test_a_place_is_none_when_no_clear_place_is_left(others, found):
    tiny = reset.Area(SHEET, (-54.0, -54.0), (333.0, 333.0))
    assert (reset.place(yellow(-325, 333), others, TOWER, tiny, random.Random(1)) is not None) is found


def test_next_move_records_the_level_it_takes_the_brick_from_and_skips_bricks_on_request():
    seen = [khaki(-325, 333), yellow(-325, 333, top=115.2)]
    first = reset.next_move(seen, TOWER, AREA, random.Random(3))
    assert (first.block.colour, first.level, first.target.surface) == ("yellow", 1, 0.0)
    assert reset.next_move(seen, TOWER, AREA, random.Random(3), skip=1).block.colour == "khaki"
    assert reset.next_move(seen, TOWER, AREA, random.Random(3), skip=2) is None


@pytest.mark.parametrize("y, step", [(470.0, 0), (481.0, 2)])
def test_too_far_names_the_first_move_past_the_handrail_limit(y, step):
    assert reset.too_far([(0, 300, 100, 0, 0), (0, y, 100, 0, 0)]) == step
