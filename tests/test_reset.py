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


@pytest.mark.parametrize(
    "a, b, gap",
    [
        ((0, 0, 0, 128, 64), (150, 0, 0, 128, 64), 22.0),
        ((0, 0, 0, 128, 64), (138, 74, 0, 128, 64), math.hypot(10, 10)),  # corner to corner
        ((0, 0, 0, 128, 64), (100, 0, 90, 128, 64), 4.0),
        ((0, 0, 0, 128, 64), (118, 0, 0, 128, 64), -10.0),
    ],
)
def test_gap_is_the_least_distance_between_footprints_or_minus_the_overlap(a, b, gap):
    assert reset.gap(a, b) == pytest.approx(gap)


@pytest.mark.parametrize(
    "target, placed, n",
    [
        (Target(-60.0, 333.0), [Target(-190.0, 340.0)], 1),  # carried right over it
        (Target(-60.0, 333.0), [Target(-190.0, 480.0)], 0),
        (Target(-60.0, 333.0), [Target(-30.0, 333.0)], 1),  # set down beside it
    ],
)
def test_crossings_counts_the_placed_bricks_a_carry_passes(target, placed, n):
    assert reset.crossings(khaki(-325, 333), target, placed) == n


def real_cell():
    from pathlib import Path

    from robot_loop.adapters.robot import calibration, vision

    real = calibration.load(Path(__file__).parent.parent / "calibration/robot.json")
    sheet = tuple(tuple(map(float, c)) for c in vision.sheet_corners(real))
    tower = stack.Tower(stack.ORDER, real.stack, real.targets, KINDS, real.park, sheet)
    area = reset.Area(sheet, real.limits.x, (real.limits.y[0], min(real.limits.y[1], reset.PLACE_MAX_Y_MM)))
    return tower, area


def least_gap(blocks, targets, tower, fixed=()):
    feet = [(t.x, t.y, t.angle, *reset.footprint(KINDS, b.kind)) for b, t in zip(blocks, targets, strict=True)]
    feet.append((tower.spot.x, tower.spot.y, tower.spot.angle, 128.0, 64.0))
    feet += [(b.x, b.y, b.angle, *reset.footprint(KINDS, b.kind)) for b in fixed]
    n = len(targets)
    return min(reset.gap(a, b) for i, a in enumerate(feet[:n]) for b in feet[i + 1:])


def test_a_plan_on_the_real_sheet_places_a_whole_tower_well_apart_and_varies_with_the_seed():
    tower, area = real_cell()
    s = tower.spot
    bricks = [Block("", kind, s.x, s.y, 0.0, stack.surface(tower.order[: n + 1], KINDS)) for n, kind in enumerate(tower.order)]
    bricks.reverse()
    plans = [reset.plan(bricks, [], tower, area, random.Random(seed)) for seed in range(20)]
    gaps = [least_gap(bricks, p, tower) for p in plans]
    assert all(None not in p for p in plans)
    assert min(gaps) >= reset.GAP_MM and sum(gaps) / len(gaps) >= 45.0  # random places kept 27 mm on average
    assert len({tuple(p) for p in plans}) == len(plans)
    for p in [t for plan in plans for t in plan]:
        assert p.y <= reset.PLACE_MAX_Y_MM and cell.inside(p.x, p.y, tower.sheet)
        assert -15.0 <= min(abs(p.angle), 90.0 - abs(p.angle)) <= 15.0


def test_a_plan_keeps_clear_of_the_bricks_that_stay_and_of_the_movers_still_to_come():
    tower, area = real_cell()
    fixed = [khaki(-60, 470, angle=90.0), yellow(-200, 360)]
    movers = [yellow(-325, 333, top=115.2), khaki(-325, 333), yellow(-150, 500)]
    for seed in range(10):
        p = reset.plan(movers, fixed, tower, area, random.Random(seed))
        assert least_gap(movers, p, tower, fixed) >= reset.GAP_MM
        assert reset.gap((p[0].x, p[0].y, p[0].angle, 128.0, 64.0), (-150.0, 500.0, 0.0, 128.0, 64.0)) >= reset.GAP_MM


@pytest.mark.parametrize("others, found", [([], True), ([khaki(-54, 333)], False)])
def test_a_plan_leaves_a_brick_unplaced_when_no_clear_place_is_left(others, found):
    tiny = reset.Area(SHEET, (-54.0, -54.0), (333.0, 333.0))
    assert (reset.plan([yellow(-325, 333)], others, TOWER, tiny, random.Random(1))[0] is not None) is found


def test_next_move_records_the_level_it_takes_the_brick_from_and_skips_bricks_on_request():
    seen = [khaki(-325, 333), yellow(-325, 333, top=115.2)]
    first = reset.next_move(seen, TOWER, AREA, random.Random(3))
    assert (first.block.colour, first.level, first.target.surface) == ("yellow", 1, 0.0)
    assert reset.next_move(seen, TOWER, AREA, random.Random(3), skip=1).block.colour == "khaki"
    assert reset.next_move(seen, TOWER, AREA, random.Random(3), skip=2) is None



def stack_ep(level, outcome, kind="khaki_tall_2x4", let_go=(-321.0, 335.0, 4.0), answer="arrived"):
    surface = stack.surface(stack.ORDER[:level], KINDS)
    return Episode(
        id=f"{level}{outcome}", source="robot", policy_version=10, time="", block=khaki(-60, 250),
        target=Target(SPOT.x, SPOT.y, 0.0, surface), correction=Correction(), outcome=outcome, task="stack", level=level,
        moves=[{"to": [let_go[0], let_go[1], 100.0, CUP_LET_GO, let_go[2]], "answer": answer}],
    )


def test_stacked_keeps_per_level_the_last_step_whose_moves_all_arrived_whatever_the_judge_said():
    steps = [stack_ep(0, "not_lifted"), stack_ep(1, "not_seated"), stack_ep(1, "dropped", let_go=(-326.0, 332.0, -2.0)),
             stack_ep(2, "move_failed", "yellow_2x4", answer="timeout")]
    record = reset.stacked(steps, KINDS)
    assert [(s.level, s.block.x, s.block.y, s.block.angle, s.block.top) for s in record] == [
        (0, -321.0, 335.0, 4.0, 76.8), (1, -326.0, 332.0, -2.0, pytest.approx(76.8 * 2)),
    ]


def test_uncorrected_takes_the_pick_correction_back_off_the_block():
    assert reset.uncorrected(khaki(-320, 330, angle=5.0), Correction(3.0, -2.0, 1.0)) == khaki(-323, 332, angle=4.0)
