import itertools
import math
import random
from dataclasses import asdict, replace

import pytest

from robot_loop.adapters import block_file
from robot_loop.application.attempt import attempt, planned
from robot_loop.domain import cell, log, stack
from robot_loop.domain.judge import judge, suggest_cause
from robot_loop.domain.learn import MAX_PRESS_MM, label, mean_landing_mm, train
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import (
    CUP_GRIP,
    CUP_LET_GO,
    CUP_OFF,
    RESEAT_LIFT_MM,
    Cup,
    carry_height,
    grip_height,
    parked,
    place_height,
    plan,
    reseat,
    seats,
)
from robot_loop.domain.policy import Policy, from_json, to_json

KINDS = block_file.load()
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
    under = top_of(placed)
    assert (step.target.x, step.target.y) == ((under[0].x, under[0].y) if under else (SPOT.x, SPOT.y))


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


@pytest.mark.parametrize(
    ("seen", "placed", "level"),
    [
        (LOOSE, (KHAKI, KHAKI), 2),  # the cameras miss the tower
        (LOOSE + [brick(KHAKI, -200, 440, 76.8)], (KHAKI, KHAKI), 2),  # they see it one brick short
        ([brick(KHAKI, -200, 440, 76.8)], (KHAKI,), None),  # the only khaki left is on the spot, not loose
    ],
)
def test_a_trusting_next_step_builds_on_the_record_and_picks_only_loose_bricks(seen, placed, level):
    step = stack.next_step(seen, placed, stack.ORDER, SPOT, KINDS, trust=True)
    assert (step and step.level) == level


@pytest.mark.parametrize(
    ("answers", "arrived"), [(["arrived", "arrived"], True), (["arrived", "timeout"], False), ([], False)]
)
def test_arrived_needs_moves_that_all_arrived(answers, arrived):
    ep = Episode(
        id="e", source="robot", policy_version=0, time="", block=brick(KHAKI, 0, 0, 76.8), target=SPOT,
        correction=Correction(), outcome="not_lifted", moves=[{"to": [], "answer": a} for a in answers],
    )
    assert stack.arrived(ep) is arrived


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


@pytest.mark.parametrize("seen", [LOOSE, [b for b in LOOSE if b.kind != KHAKI], []])
@pytest.mark.parametrize("kind", [KHAKI, YELLOW])
def test_the_carry_clears_the_whole_tower_less_the_held_brick_whatever_the_cameras_miss(kind, seen):
    height = stack.body_height(kind, KINDS)
    block = brick(kind, 0, 280, height)
    clear = stack.clear_of(stack.ORDER, KINDS, kind)
    carry = carry_height(block, seen, 0.0, height, clear)
    assert clear == pytest.approx(230.4 - height)
    assert carry == pytest.approx(230.4 + 25.0) and carry - height >= clear + 25.0


def test_a_real_stack_step_judges_the_second_look_when_the_first_misses_the_khaki():
    picked = brick(KHAKI, -400.0, 280.0, 76.8)
    standing = brick(KHAKI, -200.0, 440.0, 153.6)
    looks = [[brick(YELLOW, 0.0, 280.0, 38.4)], [standing]]

    class Body:
        def look(self):
            return looks.pop(0)

        def move(self, *_):
            return "arrived"

        def snapshot(self):
            return ""

        def state(self):
            return {}

    ep = attempt(
        Body(), Policy(0), picked, Target(-200.0, 440.0, surface=76.8), "robot",
        height=76.8, level=1, task="stack",
    )
    assert ep.outcome == "placed" and ep.seen == [asdict(standing)] and looks == []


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
    ep = attempt(Still(), Policy(1, {f"{YELLOW}@3": place}), brick(YELLOW, 0, 280, 38.4), SPOT, "fake", level=3, task="stack")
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
    assert stack.towers(eps, 4) == (1, 2) and stack.stack_rate(eps, 4) == 0.5


def stacked(outcome, landed, stack_id="s1"):
    target = Target(-200, 440, surface=153.6)
    seen = [{"colour": "yellow", "kind": YELLOW, "x": target.x + landed[0], "y": target.y + landed[1],
             "angle": 0.0, "top": 192.0}]
    return Episode("i", "robot", 0, "t", brick(YELLOW, 0, 280, 38.4), target, Correction(), outcome,
                   task="stack", level=2, stack_id=stack_id, seen=seen)


def test_place_training_cancels_where_blocks_landed_per_kind_and_level():
    eps = [stacked("placed", (3.0 + i, -2.0)) for i in (-1, 0, 1)]
    learned = train(eps, Policy(0)).place(YELLOW, 2)
    assert (learned.dx, learned.dy) == (pytest.approx(-3.0), pytest.approx(2.0))
    assert train(eps, Policy(0)).place(YELLOW, 3) == Correction()


def test_place_training_skips_stack_steps_without_a_stack_id():
    eps = [stacked("placed", (3.0 + i, -2.0), stack_id="") for i in (-1, 0, 1)]
    assert train(eps, Policy(0)).place(YELLOW, 2) == Correction()


@pytest.mark.parametrize(("outcomes", "press"), [(["placed"] * 4, 0.0), (["not_seated", "placed", "placed"], 1.0)])
def test_place_training_presses_harder_when_blocks_sit_high(outcomes, press):
    eps = [stacked(o, (0.0, 0.0)) for o in outcomes]
    assert train(eps, Policy(0)).place(YELLOW, 2).press == press


def test_bricks_that_landed_off_the_studs_never_raise_the_press():
    eps = [stacked("placed", (0.5, -0.5)) for _ in range(3)] + [stacked("not_seated", (8.0, 0.0)) for _ in range(3)]
    assert train(eps, Policy(0)).place(YELLOW, 2).press == 0.0


def test_press_stops_at_its_cap():
    eps = [stacked("not_seated", (0.0, 0.0)) for _ in range(3)]
    old = Policy(0, {f"{YELLOW}@2": Correction(press=MAX_PRESS_MM)})
    assert train(eps, old).place(YELLOW, 2).press == MAX_PRESS_MM


def test_press_can_grow_past_2mm_toward_a_stud():
    eps = [stacked("not_seated", (0.0, 0.0)) for _ in range(3)]
    old = Policy(0, {f"{YELLOW}@2": Correction(press=2.0)})
    assert train(eps, old).place(YELLOW, 2).press == 3.0


def test_a_dropped_brick_at_the_right_height_teaches_where_it_landed():
    """Outside the 10 mm placed test, and outside the old 15 mm window, still a landing."""
    eps = [stacked("dropped", (12.0, -16.0)) for _ in range(3)]
    learned = train(eps, Policy(0)).place(YELLOW, 2)
    assert (learned.dx, learned.dy) == (pytest.approx(-12.0), pytest.approx(16.0))


def test_a_placed_unstack_onto_the_plate_still_teaches_the_pick():
    """An unstack records the tower top on the block, and the body height once the brick is on the plate."""
    down = {"colour": "yellow", "kind": YELLOW, "x": 0.0, "y": 280.0, "angle": 0.0, "top": 38.4}
    placed = Episode(
        "i", "robot", 0, "t", brick(YELLOW, -200, 440, 192.0), Target(0, 280),
        Correction(dx=5.0), "placed", seen=[down], task="unstack",
    )
    assert label(placed) == (5.0, 0.0)
    learned = train([placed] * 3, Policy(0)).correction(brick(YELLOW, 0, 0, 38.4))
    assert learned.dx == pytest.approx(5.0)
    still_up = {"colour": "yellow", "kind": YELLOW, "x": 0.0, "y": 280.0, "angle": 0.0, "top": 192.0}
    marked = replace(placed, seen=[still_up])
    assert label(marked) is None


def test_a_placed_mark_the_cameras_do_not_see_teaches_no_pick():
    far = {"colour": "yellow", "kind": YELLOW, "x": 0.0, "y": 280.0, "angle": 0.0, "top": 38.4}
    missed = [
        Episode("i", "robot", 0, "t", brick(YELLOW, 0, 280, 38.4), Target(-200, 440), Correction(dx=5.0), "placed", seen=[far])
        for _ in range(3)
    ]
    assert YELLOW not in train(missed, Policy(0)).corrections
    on_spot = {"colour": "yellow", "kind": YELLOW, "x": -200.0, "y": 440.0, "angle": 0.0, "top": 38.4}
    hit = [
        Episode("i", "robot", 0, "t", brick(YELLOW, 0, 280, 38.4), Target(-200, 440), Correction(dx=5.0), "placed", seen=[on_spot])
        for _ in range(3)
    ]
    assert train(hit, Policy(0)).correction(brick(YELLOW, 0, 0, 38.4)).dx == pytest.approx(5.0)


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


@pytest.mark.parametrize(("offset", "home"), [(0.0, True), (4.75, True), (4.76, False), (6.8, False)])
def test_a_pushed_brick_seats_inside_the_stud_capture(offset, home):
    assert seats(offset) is home


def test_the_stud_capture_seats_at_least_four_times_what_a_one_millimetre_window_does():
    """Across the 10 mm the judge still calls on-target, the capture seats the landings a 1 mm window leaves on the studs."""
    offsets = [i * 0.25 for i in range(41)]
    window = sum(offset <= 1.0 for offset in offsets)
    assert sum(seats(offset) for offset in offsets) >= 4 * window


@pytest.mark.parametrize(
    ("surface", "press", "seat", "push", "pushes"),
    [
        (0.0, 0.0, 0.0, 3.0, []),
        (0.0, 0.0, 2.0, 0.0, [36.4]),
        (153.6, 0.0, 0.0, 0.0, [192.0]),
        (153.6, 0.0, 0.0, 3.0, [189.0]),
        (153.6, 0.0, 2.0, 0.0, [190.0]),
        (153.6, 4.0, 2.0, 3.0, [183.0]),
    ],
)
def test_plan_pushes_the_placed_brick_below_its_seated_top_when_on_a_brick_or_seated(surface, press, seat, push, pushes):
    target, place = Target(-200, 440, surface=surface), Correction(press=press)
    moves = plan(brick(YELLOW, 0, 280, 38.4), target, 38.4, Correction(), place, 50, 230, seat, Cup(push=push))
    let_go = [m[3] for m in moves].index(CUP_LET_GO)
    after = moves[let_go + 1:-1]
    assert [pytest.approx(m[2]) for m in after] == pushes and all(m[3] == CUP_OFF for m in after)


def test_an_unstack_step_places_with_the_level_0_correction_and_keeps_its_level():
    class Still:
        def look(self):
            return []

        def move(self, *_):
            return "arrived"

        def snapshot(self):
            return ""

        def state(self):
            return {}

    policy = Policy(1, {f"{YELLOW}@3": Correction(dx=4.0, dy=-3.0, press=6.0)})
    top, free = brick(YELLOW, -200, 440, 230.4), Target(0.0, 280.0)
    _, moves = planned(policy, top, free, 0.0, random.Random(1), 38.4, 3, (), "unstack")
    let_go = next(m for m in moves if m[3] == CUP_LET_GO)
    assert let_go[:3] == (pytest.approx(0.0), pytest.approx(280.0), pytest.approx(38.4 + 1.0))
    ep = attempt(Still(), policy, top, free, "fake", height=38.4, level=3, task="unstack")
    assert (ep.place, ep.level) == (Correction(), 3)


@pytest.mark.parametrize(
    ("park", "last"),
    [(None, None), ((100.0, 650.0, 280.0), (100.0, 650.0, 280.0, CUP_OFF, 30.0)), ((100.0, 650.0, 50.0), (100.0, 650.0, 120.0, CUP_OFF, 30.0))],
)
def test_the_empty_cup_parks_no_lower_than_it_left_the_target(park, last):
    moves = [(0.0, 280.0, 120.0, CUP_LET_GO, 30.0), (0.0, 280.0, 120.0, CUP_OFF, 30.0)]
    assert parked(moves, park) == (moves if park is None else [*moves, last])


def run_step(source, version, stack_id, level, outcome, task="stack"):
    return Episode("i", source, version, "t", brick(YELLOW, 0, 0, 38.4), SPOT, Correction(), outcome,
                   task=task, level=level, stack_id=stack_id)


def test_rates_by_version_gives_each_source_its_towers_and_runs_per_version_oldest_first():
    eps = [
        run_step("sim", 1, "a", 3, "placed"), run_step("sim", 1, "b", 0, "dropped"),
        run_step("sim", 0, "c", 3, "placed"), run_step("robot", 0, "d", 1, "not_seated"),
        run_step("robot", 0, "", 3, "placed"), run_step("robot", 0, "e", 0, "placed", task="unstack"),
    ]
    assert stack.rates_by_version(eps, 4) == {"robot": [(0, 0, 1)], "sim": [(0, 1, 1), (1, 1, 2)]}


def test_level_success_counts_placed_and_tried_steps_per_level():
    steps = [run_step("sim", 0, "a", 0, "placed"), run_step("sim", 0, "a", 1, "dropped"), run_step("sim", 0, "b", 0, "placed")]
    assert stack.level_success(steps) == {0: (2, 2), 1: (0, 1)}


def test_reset_steps_are_counted_by_source_and_version():
    eps = [run_step("robot", 8, "", 0, "placed", task="reset"), run_step("robot", 8, "", 0, "dropped", task="reset"),
           run_step("robot", 10, "", 0, "placed", task="reset"), run_step("robot", 8, "a", 0, "placed")]
    assert stack.reset_steps(eps) == {("robot", 8): 2, ("robot", 10): 1}


@pytest.mark.parametrize(
    ("steps", "mean"),
    [
        ([("placed", (3.0, 4.0)), ("not_seated", (6.0, 8.0)), ("dropped", (0.0, 0.0))], 5.0),
        ([("placed", (40.0, 0.0))], None),
        ([("dropped", (40.0, 0.0))], None),
    ],
)
def test_mean_landing_error_averages_the_bricks_seen_landed_near_their_target(steps, mean):
    assert mean_landing_mm([stacked(outcome, landed) for outcome, landed in steps]) == mean


def test_newest_versions_keeps_each_sources_newest_two_when_one_source_is_ahead():
    keys = [("sim", 4), ("robot", 3), ("sim", 10), ("sim", 2), ("robot", 1), ("fake", 0)]
    assert stack.newest_versions(keys) == [("fake", 0), ("robot", 1), ("robot", 3), ("sim", 4), ("sim", 10)]


SHEET = ((-400.0, 250.0), (100.0, 250.0), (100.0, 650.0), (-400.0, 650.0))
SET_UP = [brick(KHAKI, -350, 550, 76.8), brick(KHAKI, -150, 550, 76.8), brick(YELLOW, 50, 550, 38.4), brick(YELLOW, 50, 300, 38.4)]


@pytest.mark.parametrize(
    ("task", "seen", "problems"),
    [
        ("stack", SET_UP, []),
        ("stack", SET_UP[:3], ["Missing: yellow_2x4 (saw 1 of 2)"]),
        ("stack", [*SET_UP, brick(YELLOW, -300, 300, 38.4)], ["Too many: yellow_2x4 (saw 3, the tower takes 2)"]),
        ("stack", [*SET_UP[:3], brick(YELLOW, -180, 450, 38.4)], ["Something is on the stack spot: yellow_2x4 at (-180, 450)"]),
        ("stack", [*SET_UP[:3], brick(YELLOW, 150, 300, 38.4)], ["yellow_2x4 at (150, 300) is off the sheet"]),
        ("stack", [*SET_UP[:3], brick(YELLOW, 50, 488, 38.4)],
         ["yellow_2x4 at (50, 550) is 62 mm from yellow_2x4; move them 80 mm apart"]),
        ("unstack", top_of(stack.ORDER), []),
        ("unstack", top_of(stack.ORDER[:3]), ["The stack spot doesn't hold the full tower of 4 bricks"]),
        ("unstack", [*top_of(stack.ORDER), SET_UP[0]], ["khaki_tall_2x4 at (-350, 550) isn't in the tower"]),
    ],
)
def test_the_cell_check_says_in_plain_words_what_stops_a_run_starting(task, seen, problems):
    tower = stack.Tower(stack.ORDER, SPOT, FREE, KINDS, sheet=SHEET)
    assert cell.problems(seen, tower, task) == problems


@pytest.mark.parametrize(
    ("task", "seen", "unsafe"),
    [
        ("stack", [*SET_UP[:3], brick(YELLOW, -180, 450, 38.4)], ["Something is on the stack spot: yellow_2x4 at (-180, 450)"]),
        ("stack", SET_UP[:2], []),
        ("stack", [*SET_UP[:3], brick(YELLOW, 150, 300, 38.4)], []),
        ("unstack", top_of(stack.ORDER[:3]), []),
    ],
)
def test_an_unattended_run_starts_unless_something_is_on_the_stack_spot_before_a_stack_run(task, seen, unsafe):
    tower = stack.Tower(stack.ORDER, SPOT, FREE, KINDS, sheet=SHEET)
    assert cell.unsafe(seen, tower, task) == unsafe


LAYOUT_SPOTS = (Target(-54.0, 333.0, 0), Target(-357.0, 514.0, 90), Target(-189.5, 514.0, 90), Target(-22.0, 514.0, 90))
LAYOUT_SHEET = ((32.3, 585.3), (-387.7, 585.3), (-387.7, 288.3), (32.3, 288.3))
LAYOUT_BOX = ((-505, 185), (125, 185), (125, 695), (-505, 695))


LAYOUT_SIZES = {name: (128.0, 64.0) for name in ("khaki_1", "khaki_2", "yellow_1", "yellow_2")}
LAYOUT_TOWER = Target(-325.0, 333.0, 0)


@pytest.mark.parametrize(
    ("a", "b", "overlaps"),
    [
        (cell.footprint(0, 0, 0, (128, 64)), cell.footprint(140, 0, 0, (128, 64)), False),
        (cell.footprint(0, 0, 0, (128, 64)), cell.footprint(100, 0, 0, (128, 64)), True),
        (cell.footprint(0, 0, 0, (128, 64)), cell.footprint(0, 90, 90, (128, 64)), True),
        (cell.footprint(0, 0, 45, (128, 64)), cell.footprint(85, -85, 45, (128, 64)), False),
        (cell.footprint(0, 0, 45, (128, 64)), cell.footprint(85, 85, 0, (128, 64)), True),
    ],
)
def test_footprints_overlap_only_when_no_axis_separates_them(a, b, overlaps):
    assert cell.overlap(a, b) is overlaps
    assert cell.overlap(b, a) is overlaps


@pytest.mark.parametrize("mode", cell.LAYOUTS)
@pytest.mark.parametrize("seed", range(40))
def test_a_start_layout_keeps_its_seed_and_every_footprint_apart_on_the_sheet(mode, seed):
    def draw():
        areas = (LAYOUT_SHEET, LAYOUT_BOX)
        return cell.layout(mode, LAYOUT_SIZES, LAYOUT_SPOTS, LAYOUT_TOWER, areas, random.Random(seed))

    bricks = draw()
    assert bricks == draw() and [b[0] for b in bricks] == list(LAYOUT_SIZES)
    assert all(-90 <= a <= 90 for *_, a in bricks)
    nearest = [min(LAYOUT_SPOTS, key=lambda s: math.dist((s.x, s.y), (x, y))) for _, x, y, _ in bricks]
    off = max(max(abs(s.x - x), abs(s.y - y)) for s, (_, x, y, _) in zip(nearest, bricks))
    if mode == "fixed":
        assert off == 0
        return
    if mode == "jittered":
        assert 0 < off <= cell.JITTER_MM
    feet = [cell.footprint(x, y, a, (128, 64)) for _, x, y, a in bricks]
    tower = cell.footprint(LAYOUT_TOWER.x, LAYOUT_TOWER.y, LAYOUT_TOWER.angle, (128, 64))
    assert all(cell.inside(x, y, area) for foot in feet for x, y in foot for area in (LAYOUT_SHEET, LAYOUT_BOX))
    assert not any(cell.overlap(a, b) for a, b in itertools.combinations([tower, *feet], 2))
    centres = [(LAYOUT_TOWER.x, LAYOUT_TOWER.y), *((x, y) for _, x, y, _ in bricks)]
    assert all(math.dist(p, q) >= stack.CLEAR_MM for p, q in itertools.combinations(centres, 2))


def test_a_layout_with_no_room_says_so():
    with pytest.raises(ValueError, match="no room"):
        cell.layout("anywhere", LAYOUT_SIZES, LAYOUT_SPOTS, Target(0.0, 0.0), (((0, 0), (200, 0), (200, 200), (0, 200)),),
                    random.Random(0), tries=5)


@pytest.mark.parametrize(("body_press", "grip"), [(None, 33.4), (12.0, 26.4)])
def test_an_attempt_grips_as_deep_as_the_body_presses(body_press, grip):
    class Still:
        def look(self):
            return []

        def move(self, *_):
            return "arrived"

        def snapshot(self):
            return ""

        def state(self):
            return {}

    body = Still()
    if body_press is not None:
        body.cup = Cup(grip_press=body_press)
    ep = attempt(body, Policy(0), brick(YELLOW, 0, 280, 38.4), SPOT, "fake")
    assert next(m["to"][2] for m in ep.moves if m["to"][3] == 1) == pytest.approx(grip)


def train_with(tmp_path, monkeypatch, *args):
    from robot_loop.adapters import local
    from robot_loop.cmd import train as train_cmd

    policies = tmp_path / "policies"
    local.save_policy(policies, Policy(0))
    local.save_policy(policies, Policy(5, {KHAKI: Correction(dx=9.0)}, trained_on=("r2:sim=500",)))

    def placed(source, dx):
        return Episode(f"{source}-{dx}", source, 0, "2026-12-05T03:00:00+00:00", brick(YELLOW, 0, 280, 38.4), SPOT,
                       Correction(dx=dx), "placed")

    rows = [placed("robot", 1.0), placed("robot", 2.0), placed("robot", 3.0), *(placed("sim", 20.0 + i) for i in range(5))]

    class Reader:
        def episodes(self, since=None, sources=()):
            return rows

    monkeypatch.setattr(train_cmd.wiring, "open_reader", lambda kind, root: Reader())
    monkeypatch.setattr("sys.argv", ["train", "--from", "r2", "--policies", str(policies), *args])
    train_cmd.main()
    return local.load_policy(policies / "v6.json"), policies


def test_train_on_the_robot_source_and_the_v0_base_learns_only_from_real_attempts(tmp_path, monkeypatch):
    new, _ = train_with(tmp_path, monkeypatch, "--source", "robot", "--base", str(tmp_path / "policies" / "v0.json"))
    assert new.trained_on == ("r2:robot=3",)
    assert new.correction(brick(YELLOW, 0, 0, 38.4)).dx == pytest.approx(2.0)
    assert KHAKI not in new.corrections


def test_train_without_a_base_builds_on_the_newest_policy(tmp_path, monkeypatch):
    new, _ = train_with(tmp_path, monkeypatch, "--source", "robot")
    assert new.correction(brick(KHAKI, 0, 0, 76.8)).dx == 9.0


@pytest.mark.parametrize(
    ("outcome", "move_cause", "cause"),
    [("placed", "", ""), ("not_lifted", "", "seal_fail"), ("dropped", "", "drop_in_carry"), ("not_seated", "", "place_offset"),
     ("move_failed", "move_rejected", "move_rejected"), ("move_failed", "", "unknown")],
)
def test_the_judge_suggests_a_cause_for_every_failed_step(outcome, move_cause, cause):
    assert suggest_cause(outcome, move_cause) == cause


@pytest.mark.parametrize(("source", "batch_id", "named"), [("sim", "sim-real-r1", "sim/real"), ("sim", "sim-r1", "sim"), ("robot", "robot-1", "robot")])
def test_trained_on_names_the_sims_camera_model(source, batch_id, named):
    from robot_loop.cmd.train import origin

    ep = Episode("i", source, 0, "t", brick(YELLOW, 0, 280, 38.4), SPOT, Correction(), "placed", batch_id=batch_id)
    assert origin(ep) == named


def placed_on(let_go, outcome="placed", level=3):
    """A stack step that let its yellow go at `let_go` (x, y, angle) above the v7 tower, judged `outcome`."""
    moves = [{"to": [*let_go[:2], 255.4, 1, let_go[2]], "answer": "arrived"},
             {"to": [*let_go[:2], 238.2, CUP_LET_GO, let_go[2]], "answer": "arrived"}]
    return Episode("e1", "robot", 7, "t", brick(YELLOW, -12, 435, 38.4), Target(-325, 333, surface=192.0), Correction(),
                   outcome, moves=moves, task="stack", level=level, stack_id="s", place=Correction(press=1.0))


@pytest.mark.parametrize(
    ("let_go", "under", "outcome", "result"),
    [
        ((-328.73, 327.39, 0.0), (-329.88, 328.88), "placed", ("placed", "")),  # v7 level 1, seated
        ((-330.12, 327.33, 0.0), (-328.13, 331.50), "placed", ("placed", "")),  # v7 level 2, seated
        ((-325.00, 333.00, 0.0), (-329.76, 327.10), "placed", ("not_seated", "place_offset")),  # v7 level 3, on the studs
        ((-325.00, 333.00, 0.0), (-329.76, 327.10), "dropped", ("dropped", "")),
    ],
)
def test_a_brick_let_go_off_the_brick_under_it_is_not_seated(let_go, under, outcome, result):
    ep = stack.on_studs(placed_on(let_go, outcome), brick(YELLOW, *under, 192.0))
    assert (ep.outcome, ep.cause) == result


def let_go_at(kind, level, let_go, outcome="placed"):
    """A v10 stack step at `level` whose cup let its brick go at `let_go` (x, y), judged `outcome`."""
    surface = stack.surface(stack.ORDER[:level], KINDS)
    moves = [{"to": [*let_go, surface + 50.0, CUP_GRIP, 0.0], "answer": "arrived"},
             {"to": [*let_go, surface + 44.2, CUP_LET_GO, 0.0], "answer": "arrived"}]
    return Episode(f"e{level}", "robot", 10, "t", brick(kind, -12, 435, 76.8), Target(-325, 333, surface=surface),
                   Correction(), outcome, moves=moves, task="stack", level=level, stack_id="s")


V10_TOWER = [let_go_at(KHAKI, 0, (-328.5, 327.2)), let_go_at(KHAKI, 1, (-330.0, 327.2))]
V10_SEEN = [brick(KHAKI, -327.0, 341.8, 153.6)]  # the 2-high tower's top, as the cameras saw it 14.6 mm off


@pytest.mark.parametrize(
    ("task", "level", "steps", "under"),
    [
        ("stack", 2, [], (-201, 441, 153.6)),
        ("stack", 2, V10_TOWER, (-330.0, 327.2, 153.6)),
        ("stack", 2, [*V10_TOWER, let_go_at(KHAKI, 1, (-331.0, 330.0), "dropped")], (-330.0, 327.2, 153.6)),
        ("stack", 2, [V10_TOWER[0], let_go_at(KHAKI, 1, (-318.0, 327.2), "not_seated"), V10_TOWER[1]],
         (-330.0, 327.2, 153.6)),
        ("stack", 1, V10_TOWER, (-328.5, 327.2, 76.8)),
        ("stack", 0, V10_TOWER, None),
        ("unstack", 2, V10_TOWER, None),
    ],
)
def test_below_is_where_the_run_let_the_level_under_go_or_else_the_seen_tower_top(task, level, steps, under):
    seen = LOOSE + ([brick(KHAKI, -201, 441, 153.6)] if level else [])
    step = stack.Step(LOOSE[1], replace(SPOT, surface=153.6 if level else 0.0), level)
    found = stack.below(seen, step, task, steps, KINDS)
    assert (found and (found.x, found.y, found.top)) == (under and pytest.approx(under))


@pytest.mark.parametrize(
    ("steps", "outcome", "reseat_to"),
    [(V10_TOWER, "placed", None), ([], "not_seated", (-327.0, 341.8))],
)
def test_the_v10_level_2_yellow_let_go_on_the_recorded_khaki_is_seated(steps, outcome, reseat_to):
    step = stack.Step(brick(YELLOW, -110, 445, 38.4), replace(SPOT, x=-325.0, y=333.0, surface=153.6), 2)
    under = stack.below(V10_SEEN, step, "stack", steps, KINDS)
    ep = stack.on_studs(let_go_at(YELLOW, 2, (-330.1, 329.1)), under)
    assert ep.outcome == outcome
    if reseat_to:
        _, place = stack.reseat_step(ep, under, 38.4)
        assert (ep.target.x + place.dx, ep.target.y + place.dy) == pytest.approx(reseat_to)


def test_a_reseat_aims_at_where_the_run_let_the_brick_under_it_go():
    step = stack.Step(brick(YELLOW, -110, 445, 38.4), replace(SPOT, x=-325.0, y=333.0, surface=153.6), 2)
    under = stack.below(V10_SEEN, step, "stack", V10_TOWER, KINDS)
    ep = replace(let_go_at(YELLOW, 2, (-318.0, 329.1)), outcome="placed")
    ep = stack.on_studs(ep, under)
    _, place = stack.reseat_step(ep, under, 38.4)
    assert ep.outcome == "not_seated"
    assert (ep.target.x + place.dx, ep.target.y + place.dy) == pytest.approx((-330.0, 327.2))


@pytest.mark.parametrize(("let_go_angle", "under_angle", "angle"), [(0.0, 1.1, 1.1), (-89.0, 89.0, -91.0), (88.0, -89.0, 91.0)])
def test_a_reseat_grips_where_the_cup_let_go_and_aims_at_the_brick_under_it(let_go_angle, under_angle, angle):
    under = Block("yellow", YELLOW, -329.8, 327.1, under_angle, 192.0)
    block, place = stack.reseat_step(placed_on((-325.0, 333.0, let_go_angle)), under, 38.4)
    assert (block.x, block.y, block.angle, block.top) == (-325.0, 333.0, let_go_angle, pytest.approx(237.2))
    target = Target(-325, 333, surface=192.0)
    assert (target.x + place.dx, target.y + place.dy, target.angle + place.angle) == pytest.approx((-329.8, 327.1, angle))
    assert place.press == 1.0


@pytest.mark.parametrize(("grip_press", "lifted"), [(5.0, 242.2), (12.0, 238.2)])
def test_a_reseat_lifts_the_brick_clear_of_the_studs_before_it_moves(grip_press, lifted):
    block, target = brick(YELLOW, -325, 333, 237.2), Target(-325, 333, surface=192.0)
    moves = reseat(block, target, 38.4, Correction(-4.8, -5.9, 1.1), 50, 262.2, 0.0, Cup(grip_press=grip_press))
    grip = 237.2 - grip_press
    assert [(m[0], m[1]) for m in moves[:4]] == [(-325, 333)] * 4
    assert [m[2:4] for m in moves] == [
        pytest.approx(v) for v in [
            (max(262.2, grip + 50), CUP_OFF), (grip + 50, CUP_OFF), (grip, CUP_GRIP), (lifted, CUP_GRIP),
            (lifted, CUP_GRIP), (238.2, CUP_GRIP), (238.2, CUP_LET_GO), (230.4, CUP_OFF), (262.2, CUP_OFF),
        ]
    ]
    assert lifted >= grip + RESEAT_LIFT_MM
    assert [(m[0], m[1], m[4]) for m in moves[4:]] == [pytest.approx((-329.8, 327.1, 1.1))] * 5


def test_a_reseat_teaches_no_pick_correction():
    ep = replace(placed_on((-325.0, 333.0, 0.0)), correction=Correction(3.0, 4.0))
    assert label(ep) == (3.0, 4.0)
    assert label(replace(ep, note=f"{stack.RESEAT_NOTE}e0")) is None


def test_the_remembered_cell_keeps_a_loose_block_the_looks_miss_and_forgets_the_one_picked():
    spot = Target(-325, 333)
    a, b = brick(KHAKI, -100, 400, 76.8), brick(YELLOW, -200, 500, 38.4)
    cell = stack.remember((), [a, b, brick(KHAKI, -325, 333, 76.8)], spot)
    assert cell == (a, b)
    moved = brick(YELLOW, -203, 502, 38.4)
    assert stack.remember(cell, [moved], spot) == (moved, a)
    assert stack.forget(cell, brick(KHAKI, -101, 401, 76.8)) == (b,)


def test_a_remembered_step_takes_the_nearest_block_of_the_next_kind_onto_the_tower_as_placed():
    spot = Target(-325, 333)
    near, far = brick(KHAKI, -250, 400, 76.8), brick(KHAKI, -50, 600, 76.8)
    step = stack.remembered_step((far, near, brick(YELLOW, -300, 450, 38.4)), (KHAKI,), stack.ORDER, spot, KINDS)
    assert (step.block, step.target, step.level) == (near, replace(spot, surface=76.8), 1)
    assert stack.remembered_step((brick(YELLOW, -300, 450, 38.4),), (KHAKI,), stack.ORDER, spot, KINDS) is None


@pytest.mark.parametrize(
    ("placed", "top", "over"),
    [((), None, ""), ((), 38.4, "yellow_2x4 with its top at 38 mm"), ((KHAKI,), 76.8, ""), ((KHAKI,), 115.2, "yellow_2x4 with its top at 115 mm")],
)
def test_the_cameras_see_something_above_the_tower_only_when_a_block_on_the_spot_stands_higher_than_it(placed, top, over):
    spot = Target(-325, 333)
    seen = [brick(YELLOW, -325, 333, top)] if top else []
    assert stack.above_tower(seen, placed, spot, KINDS) == over
