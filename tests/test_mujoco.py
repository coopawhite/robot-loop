"""The MuJoCo cell matches the URDF poses and the TOUCH move contract."""

import math
import random

import numpy as np
import pytest

from robot_loop.adapters import block_file
from robot_loop.adapters.isaac.body import camera_error, look_noise_mm
from robot_loop.adapters.isaac.touch import SHEET_Z, lip_world
from robot_loop.adapters.mujoco.body import MuJoCoBody, ViewerClosed
from robot_loop.adapters.mujoco.cell import LIGHT, Cell
from robot_loop.adapters.robot import calibration
from robot_loop.application.stack_run import stack_run
from robot_loop.cmd.run_mujoco import SQUARE, pose_report, tower_errors
from robot_loop.domain import stack
from robot_loop.domain.moves import CUP_GRIP, CUP_OFF, grip_height
from robot_loop.domain.policy import Policy


@pytest.fixture(scope="module")
def cell():
    return Cell()


@pytest.fixture(scope="module")
def body():
    return MuJoCoBody(speed=5)


def test_poses_and_the_plate_match_the_urdf(cell):
    report = pose_report(cell)
    assert all(row["joint_error_rad"] < 0.01 for row in report)
    assert all(row["flange_error_mm"] < 1 for row in report)
    assert all(row["cup_error_mm"] < 1 for row in report)
    assert abs(float(cell.frame_m("plate")[2]) * 1000 + 330) < 1


def test_a_settled_move_puts_the_cup_within_a_tenth_of_a_millimetre():
    body = MuJoCoBody(speed=5)
    x, y, height = -240.0, 420.0, 40.0
    assert body.move(x, y, height, 0, 0) == "arrived"
    assert np.linalg.norm(body.cup_tip_mm() - lip_world(x, y, height)) < 0.1


def test_a_square_returns_and_bad_targets_are_refused(body):
    start = SQUARE[0]
    answers = [body.move(*start, 100.0, 0, 0)]
    before = body.cup_tip_mm()
    answers += [body.move(x, y, 100.0, 0, 0) for x, y in SQUARE[1:]]
    after = body.cup_tip_mm()
    assert answers == ["arrived"] * 5
    assert np.linalg.norm(after - before) < 1
    assert np.linalg.norm(after - lip_world(*start, 100.0)) < 1
    assert body.move(200.0, 420.0, 100.0, 0, 0) == "rejected"
    assert body.move(-505.0, 695.0, 300.0, 0, 0) == "timeout"


def test_a_seed_repeats_its_layouts_and_each_cycle_moves_the_bricks():
    from robot_loop.adapters.isaac.body import real_camera
    from robot_loop.cmd.run_mujoco import _scene
    from robot_loop.domain import stack

    body = MuJoCoBody(speed=5)
    cal = calibration.load("calibration/robot.json")
    tower = stack.Tower(
        stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park
    )
    sheet = tuple(
        cal.to_world(x, y) for x, y in ((0, 0), (420, 0), (420, 297), (0, 297))
    )
    (x0, x1), (y0, y1) = cal.limits.x, cal.limits.y
    areas = (sheet, ((x0, y0), (x1, y0), (x1, y1), (x0, y1)))

    def draw():
        rng = random.Random(4)
        real_camera(rng)
        return [_scene(body, tower, rng, "anywhere", areas) for _ in range(3)]

    first = draw()
    assert first == draw()
    places = [
        frozenset((name, round(x, 1), round(y, 1)) for name, x, y, _ in scene[0])
        for scene in first
    ]
    assert len(places) == len(set(places))


def test_a_landing_past_the_stud_capture_rests_on_the_studs():
    body = MuJoCoBody(speed=5)
    body.land_bias_mm = (8.0, 0.0)
    body.place("khaki_tall_2x4_1", -240.0, 420.0, SHEET_Z + 1.0, 0.0)
    body.place("yellow_2x4_1", -80.0, 420.0, SHEET_Z + 1.0, 0.0)
    body.settle(30)
    yellow = body.truth_of("yellow_2x4_1")
    assert (
        body.move(yellow.x, yellow.y, grip_height(yellow), CUP_GRIP, 0.0) == "arrived"
    )
    under = body.truth_of("khaki_tall_2x4_1")
    lip = under.top + yellow.top
    assert body.move(under.x, under.y, lip, CUP_OFF, 0.0) == "arrived"
    landed = body.truth_of("yellow_2x4_1")
    assert math.dist((landed.x, landed.y), (under.x, under.y)) > 4
    assert landed.top > under.top + yellow.top + 4


def test_a_brick_within_the_stud_capture_seats_on_the_brick_below():
    body = MuJoCoBody(speed=5)
    body.place("khaki_tall_2x4_1", -240.0, 420.0, SHEET_Z + 1.0, 0.0)
    body.place("yellow_2x4_1", -80.0, 420.0, SHEET_Z + 1.0, 0.0)
    body.settle(30)
    yellow = body.truth_of("yellow_2x4_1")
    assert (
        body.move(yellow.x, yellow.y, grip_height(yellow), CUP_GRIP, 0.0) == "arrived"
    )
    under = body.truth_of("khaki_tall_2x4_1")
    lip = under.top + yellow.top
    assert body.move(under.x + 3.0, under.y, lip, CUP_OFF, 0.0) == "arrived"
    seated = body.truth_of("yellow_2x4_1")
    assert abs(seated.x - under.x) < 1 and abs(seated.y - under.y) < 1
    assert abs(seated.top - (under.top + yellow.top)) < 2


def test_a_tower_seats_on_the_studs():
    report = tower_errors(MuJoCoBody())
    assert all(
        row["drift_mm"] < 1 and abs(row["height_error_mm"]) < 1 and row["tilt_deg"] < 2
        for row in report.values()
    )


def test_the_cup_carries_a_brick_it_lands_on_and_misses_one_beside_its_cup_room():
    body = MuJoCoBody(speed=5)
    body.place("yellow_2x4_1", -240.0, 420.0, SHEET_Z + 1.0, 0.0)
    body.settle(60)
    seen = body.look()
    assert [block.kind for block in seen] == ["yellow_2x4"]
    block = seen[0]
    assert body.move(block.x, block.y, grip_height(block), CUP_GRIP, 0.0) == "arrived"
    assert body.state()["holding"]
    before = body.pose("yellow_2x4_1")[0][2]
    assert body.move(block.x, block.y, 150.0, CUP_GRIP, 0.0) == "arrived"
    lifted = body.pose("yellow_2x4_1")[0]
    assert lifted[2] > before + 40
    assert body.move(-140.0, 520.0, 150.0, CUP_OFF, 0.0) == "arrived"
    bottom, _, tilt = body.pose("yellow_2x4_1")
    assert abs(bottom[0] + 140) < 3 and abs(bottom[1] - 520) < 3
    assert abs(bottom[2] - SHEET_Z) < 2 and tilt < 2

    body.place("khaki_tall_2x4_1", -240.0, 420.0, SHEET_Z + 1.0, 0.0)
    body.settle(60)
    tall = body.truth_of("khaki_tall_2x4_1")
    assert (
        body.move(tall.x + 12.0, tall.y, grip_height(tall), CUP_GRIP, 0.0) == "arrived"
    )
    assert body.state()["holding"] is False


def test_a_stack_run_builds_the_tower():
    body = MuJoCoBody(speed=5)
    cal = calibration.load("calibration/robot.json")
    tower = stack.Tower(
        stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park
    )
    rng = random.Random(0)
    body.scatter(tower.free, rng)
    steps, placed, why = stack_run(
        body,
        Policy(version=0),
        tower,
        "stack",
        (),
        "mujoco",
        lambda t: None,
        rng,
        say=lambda *_: None,
        truth=body.truth,
    )
    assert why == "", why
    assert placed == stack.ORDER
    assert [ep.outcome for ep in steps] == ["placed"] * len(stack.ORDER)


def test_a_watched_step_syncs_until_the_window_closes():
    body = MuJoCoBody(speed=5)
    synced = []

    class Window:
        def __init__(self):
            self.open = True

        def is_running(self):
            return self.open

        def sync(self):
            synced.append(body.cell.data.time)

    body.watch(Window())
    body.settle(2)
    assert len(synced) == 2
    body._viewer.open = False
    with pytest.raises(ViewerClosed):
        body.settle(1)
    assert len(synced) == 2


def test_look_adds_the_measured_camera_error_and_noise():
    assert camera_error(random.Random(7)) == (5.32, 7.41)
    body = MuJoCoBody(speed=5)
    body.place("yellow_2x4_1", -240.0, 420.0, SHEET_Z + 1.0, 0.0)
    body.settle(30)
    body.camera_error = (5.32, 7.41)
    body.noise_mm = look_noise_mm()
    body.rng = random.Random(8)
    seen = body.look()[0]
    truth = body.truth_of("yellow_2x4_1")
    probe = random.Random(8)
    sx, sy = body.noise_mm
    assert seen.x == round(truth.x + 5.32 + probe.gauss(0, sx), 2)
    assert seen.y == round(truth.y + 7.41 + probe.gauss(0, sy), 2)


def test_bricks_stand_apart_and_the_cameras_take_the_batch_nudge():
    body = MuJoCoBody(speed=5)
    body.scatter_sheet(random.Random(1))
    bricks = [body.pose(name) for name in body.on_table]
    assert len(bricks) == 4
    for bottom, yaw, tilt in bricks:
        assert -400 <= bottom[0] <= -20 and 300 <= bottom[1] <= 540
        assert abs(yaw) <= 35 and tilt < 5
    for i, (a, _, _) in enumerate(bricks):
        for b, _, _ in bricks[i + 1 :]:
            assert math.dist(a[:2], b[:2]) >= 140
    body.vary(random.Random(2))
    assert LIGHT[0] <= body.light <= LIGHT[1]
    cid, base, _ = body.cell.cameras["cam_a"]
    assert np.allclose(base, [0.0447, 0.7264, 0.788], atol=1e-4)
    assert np.allclose(
        body.cell.model.cam_pos[cid], base + np.asarray(body.camera_shift) / 1000
    )
    assert np.allclose(
        body.cell.model.light_diffuse[body.cell.light], body.light / 1000.0
    )


def test_a_dimmer_light_changes_what_the_cameras_see():
    body = MuJoCoBody(speed=30)
    assert body.move(120, 440, 300, CUP_OFF, 0) == "arrived"
    body.place("yellow_2x4_1", -40.0, 480.0, SHEET_Z + 1.0, 0.0)
    body.on_table = ("yellow_2x4_1",)
    body.settle(5)
    body.see()
    body.light = 1100
    body._apply_scene()
    seen = body.look()
    assert len(seen) == 1
    assert seen[0].colour == "yellow"
    assert math.dist((seen[0].x, seen[0].y), (-40.0, 480.0)) < 5
    bright = float(body.cell.pictures()["cam_a"].mean())
    body.light = 200
    body._apply_scene()
    assert float(body.cell.pictures()["cam_a"].mean()) < bright / 2
    assert body.look() == []


def test_the_real_khaki_offset_is_what_a_real_pick_cancels():
    body = MuJoCoBody(speed=5)
    body.place("khaki_tall_2x4_1", -80.0, 400.0, SHEET_Z + 1.0, 0.0)
    body.settle(5)
    body.camera_error = (0.0, 0.0)
    body.noise_mm = (0.0, 0.0)
    body.pick_offset = {"khaki_tall_2x4": (-3.8, -7.9)}
    seen = body.look()[0]
    truth = body.truth_of("khaki_tall_2x4_1")
    assert (seen.x, seen.y) == (round(truth.x + 3.8, 2), round(truth.y + 7.9, 2))
    assert (round(seen.x - 3.8, 2), round(seen.y - 7.9, 2)) == (
        round(truth.x, 2),
        round(truth.y, 2),
    )


def test_the_local_cell_presses_as_far_as_the_arm():
    from robot_loop.adapters.robot import calibration
    from robot_loop.application.attempt import grip_press_of

    body = MuJoCoBody(speed=5)
    assert grip_press_of(body) == calibration.load("calibration/robot.json").grip_press
