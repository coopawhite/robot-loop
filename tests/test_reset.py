import math
import random

import pytest

from robot_loop.adapters import block_file
from robot_loop.domain import cell, reset, stack
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import CUP_LET_GO

KINDS = block_file.load()
SPOT = Target(-325.0, 333.0)
SHEET = ((-420.0, 150.0), (0.0, 150.0), (0.0, 447.0), (-420.0, 447.0))
TOWER = stack.Tower(stack.ORDER, SPOT, (Target(-54.0, 333.0), Target(-189.5, 250.0, 90.0)), KINDS, work_area=SHEET)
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


def test_reset_places_are_clear_inside_the_work_area_and_box_and_vary_with_the_seed():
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



def stack_ep(level, outcome, kind="khaki_tall_2x4", let_go=(-321.0, 335.0, 4.0)):
    surface = stack.surface(stack.ORDER[:level], KINDS)
    return Episode(
        id=f"{level}{outcome}", source="robot", policy_version=10, time="", block=khaki(-60, 250),
        target=Target(SPOT.x, SPOT.y, 0.0, surface), correction=Correction(), outcome=outcome, task="stack", level=level,
        moves=[{"to": [let_go[0], let_go[1], 100.0, CUP_LET_GO, let_go[2]]}],
    )


def test_stacked_keeps_per_level_the_last_brick_left_on_the_spot_where_the_cup_let_it_go():
    steps = [stack_ep(0, "placed"), stack_ep(1, "not_seated"), stack_ep(1, "not_seated", let_go=(-326.0, 332.0, -2.0)),
             stack_ep(2, "dropped", "yellow_2x4")]
    record = reset.stacked(steps, KINDS)
    assert [(s.level, s.block.x, s.block.y, s.block.angle, s.block.top) for s in record] == [
        (0, -321.0, 335.0, 4.0, 76.8), (1, -326.0, 332.0, -2.0, pytest.approx(76.8 * 2 + 6.8)),
    ]


@pytest.mark.parametrize("seen, levels", [
    ([yellow(-60, 250)], [1, 0]),  # the cameras miss the whole tower
    ([khaki(-323, 334, top=76.8)], [1]),  # they see level 0 only
    ([khaki(-325, 333, top=153.6)], []),  # they see the top, seated rather than on its studs
])
def test_unseen_lists_the_recorded_bricks_above_the_highest_one_seen_top_first(seen, levels):
    record = reset.stacked([stack_ep(0, "placed"), stack_ep(1, "not_seated")], KINDS)
    assert [s.level for s in reset.unseen(record, seen, SPOT)] == levels


def test_uncorrected_takes_the_pick_correction_back_off_the_block():
    assert reset.uncorrected(khaki(-320, 330, angle=5.0), Correction(3.0, -2.0, 1.0)) == khaki(-323, 332, angle=4.0)
