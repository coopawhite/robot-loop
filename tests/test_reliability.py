import math
from dataclasses import replace

import pytest

from robot_loop.application import paired_stack
from robot_loop.cmd.query import with_rate_intervals
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.reliability import (
    Pair,
    paired_gate,
    wilson,
    zero_failure_runs,
)
from robot_loop.domain.stack import Tower
from robot_loop.domain.stack_reliability import stage_counts
from robot_loop.ports import NoSheet

LAYOUTS = tuple(str(i) for i in range(16))


@pytest.mark.parametrize(
    ("baseline", "candidate", "decision", "bounds"),
    [
        (False, True, "promote", (0.0125 ** (1 / 8), 1)),
        (True, False, "reject", (0, 1 - 0.0125 ** (1 / 8))),
        (True, True, "abstain", (0, 1)),
    ],
)
def test_paired_direction_and_adjusted_intervals(baseline, candidate, decision, bounds):
    gate = paired_gate(
        LAYOUTS, [Pair(key, baseline, candidate) for key in LAYOUTS], (8, 16)
    )
    assert gate.decision == decision
    assert gate.looks[0].pairs == 8
    assert (gate.looks[0].lower, gate.looks[0].upper) == pytest.approx(bounds)


@pytest.mark.parametrize(
    "bad_pair",
    [None, Pair("8", False, None), Pair("0", False, True), Pair("dev", False, True)],
)
def test_incomplete_or_malformed_planned_look_cannot_promote(bad_pair):
    pairs = [Pair(key, False, True) for key in LAYOUTS[:7]]
    if bad_pair is not None:
        pairs.append(bad_pair)
    gate = paired_gate(LAYOUTS, pairs, (8, 16))
    assert gate.decision == "abstain"
    assert not gate.looks


def test_ties_count_toward_the_look_and_supply_no_discordant_evidence():
    pairs = [Pair(key, False, i < 5) for i, key in enumerate(LAYOUTS)]
    gate = paired_gate(LAYOUTS, pairs, (8, 16))
    assert gate.decision == "abstain"
    assert [(x.pairs, x.candidate_only, x.baseline_only) for x in gate.looks] == [
        (8, 5, 0),
        (16, 5, 0),
    ]
    assert gate.looks[-1].lower == pytest.approx(0.0125 ** (1 / 5))


def test_balanced_discordance_does_not_cross_either_bound():
    pairs = [Pair(key, i % 2 == 0, i % 2 == 1) for i, key in enumerate(LAYOUTS)]
    gate = paired_gate(LAYOUTS, pairs, (8, 16))
    assert gate.decision == "abstain"
    lo, hi = gate.looks[-1].lower, gate.looks[-1].upper
    assert lo == pytest.approx(1 - hi)
    tail = sum(math.comb(16, k) * lo**k * (1 - lo) ** (16 - k) for k in range(8, 17))
    assert tail == pytest.approx(0.0125)


def test_disjoint_kind_layouts_and_deterministic_interleaving():
    kinds = ("khaki", "khaki", "yellow", "yellow")
    dev, holdout = paired_stack.split_layouts(4, kinds, 8, 16, 152)
    assert (dev, holdout) == paired_stack.split_layouts(4, kinds, 8, 16, 152)
    patterns = lambda plan: {tuple(sorted(zip(layout.spots, kinds))) for layout in plan}
    assert len(patterns(dev)) == 2
    assert len(patterns(holdout)) == 4
    assert not patterns(dev) & patterns(holdout)
    assert len({(layout.spots, layout.offsets) for layout in dev + holdout}) == 24
    assert {layout.candidate_first for layout in holdout} == {False, True}


def test_each_trial_resets_in_plan_order_and_counts_zero_moves(monkeypatch):
    seen = []
    layout = paired_stack.Layout("one", (0,), ((0, 0, 0),), 7, True)
    tower = Tower(("one",), Target(0, 0), (), {})

    def run(body, policy, tower, task, placed, source, publish, rng, **kwargs):
        seen.append((policy, rng.random()))
        if policy == "baseline":
            raise NoSheet("camera missing")
        return [], (), "no block seen"

    monkeypatch.setattr(paired_stack, "stack_run", run)
    rows = list(
        paired_stack.stack_trials(
            None, tower, [layout], "baseline", "candidate", seen.append, "fake"
        )
    )
    assert seen[::2] == [layout, layout]
    assert [item[0] for item in seen[1::2]] == ["candidate", "baseline"]
    assert seen[1][1] == seen[3][1]
    assert rows[0][1]["candidate"].completed is False
    assert rows[0][1]["baseline"].completed is None


def test_stage_denominators_follow_observed_checkpoints_and_retries():
    def move(cup, held):
        return {
            "answer": "arrived",
            "to": [0, 0, 0, cup, 0],
            "state": {"holding": held},
        }

    ep = Episode(
        "1",
        "fake",
        0,
        "",
        Block("khaki", "brick", 0, 0, 0, 1),
        Target(0, 0),
        Correction(),
        "placed",
        moves=[move(1, True), move(1, True), move(1, True), move(2, False)],
    )
    pick_fail = replace(ep, moves=[move(1, False)] * 3, outcome="not_lifted")
    not_seated = replace(ep, outcome="not_seated")
    unknown = replace(ep, moves=[])
    steps = [[pick_fail, ep], [not_seated], [unknown]]
    assert stage_counts(steps, retries=False) == {
        "pick": (1, 1, 1),
        "carry": (1, 0, 0),
        "place": (1, 0, 0),
        "seat": (0, 1, 0),
    }
    assert stage_counts(steps, retries=True) == {
        "pick": (2, 0, 1),
        "carry": (2, 0, 0),
        "place": (2, 0, 0),
        "seat": (1, 1, 0),
    }


def test_basin_count_rows_use_the_same_wilson_bounds():
    (row,) = with_rate_intervals([{"successes": 16, "n": 16}])
    assert row["rate"] == 1
    assert (row["wilson_95_low"], row["wilson_95_high"]) == pytest.approx(
        (0.80639, 1.0), abs=1e-5
    )
    assert wilson(0, 16) == pytest.approx((0, 0.19361), abs=1e-5)


@pytest.mark.parametrize(
    ("target", "required"), [(0.9, 29), (0.99, 299), (0.999, 2995)]
)
def test_fixed_sample_early_nine_is_below_confidence_target(target, required):
    assert zero_failure_runs(target) == required
    assert target**required <= 0.05 < target ** (required - 1)
