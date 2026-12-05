import math

import pytest

from robot_loop.domain.reliability import (
    Pair,
    paired_gate,
    zero_failure_runs,
)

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


@pytest.mark.parametrize(
    ("target", "required"), [(0.9, 29), (0.99, 299), (0.999, 2995)]
)
def test_fixed_sample_early_nine_is_below_confidence_target(target, required):
    assert zero_failure_runs(target) == required
    assert target**required <= 0.05 < target ** (required - 1)
