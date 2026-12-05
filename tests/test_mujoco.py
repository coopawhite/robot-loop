"""The MuJoCo cell matches the URDF poses and the TOUCH move contract."""

import random

import numpy as np
import pytest

from robot_loop.adapters import block_file
from robot_loop.adapters.isaac.touch import SHEET_Z, lip_world
from robot_loop.adapters.mujoco.body import MuJoCoBody, ViewerClosed
from robot_loop.adapters.mujoco.cell import Cell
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
