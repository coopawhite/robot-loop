import random
from dataclasses import replace

import pytest

from robot_loop.adapters import block_file
from robot_loop.adapters.fake.world import World
from robot_loop.adapters.robot import calibration
from robot_loop.application.recovery_benchmark import paired_cycles
from robot_loop.application.stack_run import stack_run
from robot_loop.domain import log, recovery, stack
from robot_loop.domain.model import Correction
from robot_loop.domain.moves import CUP_OFF
from robot_loop.domain.policy import Policy
from sim.recovery_trace import TraceBody


@pytest.fixture
def trace():
    cal = calibration.load("calibration/robot.json")
    tower = stack.Tower(stack.ORDER, cal.stack, cal.targets, block_file.load())
    world = World([], bias=(0, 0), noise_mm=0)
    world.scatter(tower.free, random.Random(1))
    return tower, world


def run_trace(trace, case, *, reseat_supported=True):
    tower, world = trace
    body = TraceBody(world, tower, case)
    episodes, placed, reason = stack_run(
        body,
        Policy(version=0),
        tower,
        "stack",
        (),
        "sim",
        lambda _: None,
        random.Random(0),
        say=lambda _: None,
        benchmark_recovery=True,
        reseat_supported=reseat_supported,
    )
    assert len(body.moves) == sum(len(episode.moves) for episode in episodes)
    return episodes, placed, reason


@pytest.mark.parametrize(
    ("case", "reseat_supported", "stop", "attempts"),
    [
        ("misaligned", True, "reseat preconditions failed", 2),
        ("aligned", False, "reseat unavailable", 2),
        ("tower_loss", True, "tower mismatch", 2),
        ("rejected", True, "move_failed", 2),
        (
            "stuck_pick",
            True,
            "retry budget exhausted (not_lifted)",
            2 + recovery.MAX_RETRIES,
        ),
    ],
)
def test_guarded_recovery_stops_at_failed_step(
    trace, case, reseat_supported, stop, attempts
):
    episodes, placed, reason = run_trace(trace, case, reseat_supported=reseat_supported)
    assert placed == trace[0].order[:1]
    assert reason == f"recovery stopped: {stop}"
    assert len(episodes) == attempts


def test_recovery_requires_confirmed_empty_tool(trace, monkeypatch):
    monkeypatch.setattr(TraceBody, "state", lambda self: {})
    episodes, _, reason = run_trace(trace, "aligned")
    assert len(episodes) == 2
    assert reason == "recovery stopped: empty tool not confirmed"


def test_reseat_uses_empty_tool_and_keeps_retry_link(trace):
    episodes, placed, reason = run_trace(trace, "aligned")
    failed, retry = episodes[1:3]
    assert (failed.outcome, retry.outcome) == ("not_seated", "placed")
    assert (retry.retry_of, retry.recovery) == (failed.id, "reseat")
    assert all(move["to"][3] == CUP_OFF for move in retry.moves)
    assert log.from_line(log.to_line(retry)) == retry
    assert '"retry_of"' not in log.to_line(failed)
    assert placed == trace[0].order
    assert not reason


def test_pick_offset_probes_opposite_sides(trace):
    block = replace(trace[1].blocks[0], angle=90)
    correction = Correction(dx=3, dy=2)
    probes = [
        recovery.offset_pick(block, correction, i) for i in range(recovery.MAX_RETRIES)
    ]
    assert [p.dx for p in probes] == pytest.approx([3, 3])
    assert [p.dy for p in probes] == pytest.approx(
        [2 - recovery.PICK_OFFSET_MM, 2 + recovery.PICK_OFFSET_MM]
    )


def test_dropped_block_is_reobserved_before_resuming(trace):
    episodes, placed, reason = run_trace(trace, "drop")
    failed, retry = episodes[1:3]
    assert failed.outcome == "dropped"
    assert retry.recovery == "reobserve"
    assert retry.block != failed.block
    assert retry.retry_of == failed.id
    assert placed == trace[0].order
    assert not reason


def test_pair_counts_cycle_that_stops_before_any_episode(trace):
    tower, world = trace
    world.blocks[0] = replace(world.blocks[0], x=tower.spot.x, y=tower.spot.y)
    body = TraceBody(world, tower, "clean")

    rows = paired_cycles(
        tower, Policy(version=0), 1, 151, lambda seed: (body, {"seed": seed})
    )

    assert len(rows) == 2
    assert rows[0]["inputs"] == rows[1]["inputs"]
    assert all(
        row["reset_requested"] and not row["full_stack"] and not row["stack_steps"]
        for row in rows
    )
    assert rows[1]["stack_stop"] == "recovery stopped: tower mismatch"
    assert not body.moves
