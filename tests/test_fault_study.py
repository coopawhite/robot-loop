import random

import pytest

from robot_loop.adapters.faults import Fault, FaultyObservation
from robot_loop.domain.model import Block
from robot_loop.ports import NoSheet
from sim.fault_study import scores, wilson


def test_injection_matches_event_severity_rate_and_fires_once():
    fault = Fault("seal_leak", 0.8, random.Random(1))
    assert not fault.inject("carry_drop")
    assert not fault.inject("seal_leak", 0.1)
    assert not fault.inject("seal_leak", 1)
    assert fault.inject("seal_leak", 1)
    assert not fault.inject("seal_leak", 1)


def test_camera_faults_leave_truth_intact():
    original = Block("yellow", "brick", 10, 20, 0, 38)

    class Body:
        def look(self):
            return [original]

    fault = Fault("camera_dropout", 1, random.Random(1))
    observed = FaultyObservation(Body(), fault, 12)
    with pytest.raises(NoSheet):
        observed.look()
    assert observed.look() == [original]
    biased = FaultyObservation(Body(), Fault("camera_bias", 1, random.Random(1)), 12)
    assert biased.look()[0].x == biased.look()[0].x == 22
    assert original.x == 10


def test_scores_attribute_oracle_regressions_and_count_silent_failures():
    placed = {"oracle": "placed"}
    failed = {"oracle": "not_lifted"}
    silent = {**failed, "reported": "placed", "injected_fault": "camera_bias"}
    detected = {**silent, "reported": "no_sheet"}
    scores_ = scores([(placed, silent), (placed, detected), (failed, detected)])
    assert scores_["detected"] == wilson(1, 2)
    assert scores_["silent_failure"] == wilson(1, 2)
    assert scores_["detected_and_recovered"] == wilson(0, 2)
    assert scores([])["detected"]["ci95"] is None
    assert wilson(0, 10)["ci95"] == pytest.approx([0, 0.27753], abs=1e-5)


@pytest.mark.parametrize("kind", ["seal_leak", "carry_drop"])
def test_fake_world_fault_changes_payload_state(kind):
    from robot_loop.adapters.fake.world import World
    from robot_loop.domain.moves import CUP_GRIP

    block = Block("yellow", "yellow_2x4", -240, 380, 0, 38.4)
    world = World([block])
    fault = Fault(kind, 1, random.Random(1))
    world.arrived(-234, 380, 33.4, CUP_GRIP, fault)
    if kind == "seal_leak":
        assert world.blocks == [block]
    else:
        assert world.held == 0
        world.arrived(-160, 480, 70, CUP_GRIP, fault)
        assert (world.blocks[0].x, world.blocks[0].y) == (-203, 430)
    assert world.held is None
    assert fault.fired
