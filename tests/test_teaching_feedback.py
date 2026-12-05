from dataclasses import asdict, dataclass

import pytest

from robot_loop.application.paired import Trial
from robot_loop.application.teaching_feedback import Round, Suite, teach_sandbox


@dataclass(frozen=True)
class Case:
    id: str
    candidate_first: bool = False


def plan(first="one", floor=0.7):
    return Round(
        (Case(first + "-train"),),
        (Suite("nominal", tuple(Case(f"{first}-{i}") for i in range(16)), floor),),
    )


@pytest.mark.parametrize(
    ("variant", "selected", "decision"),
    [
        ("pass", "v1", "promote"),
        ("floor", "v0", "promote"),
        ("tie", "v0", "abstain"),
        ("missing", "v0", "abstain"),
        ("mismatch", "v0", "abstain"),
        ("regression", "v0", "reject"),
    ],
)
def test_feedback_uses_only_valid_improvement_above_the_floor(
    variant, selected, decision
):
    calls = []

    def train(baseline, development):
        calls.append((baseline, [case.id for case in development]))
        return f"v{len(calls)}"

    def observe(case, policy):
        i = int(case.id.rsplit("-", 1)[1])
        if variant == "regression":
            completed = policy == "v0"
        elif variant == "tie":
            completed = False
        else:
            completed = policy != "v0" and (variant != "floor" or i < 8)
        setup = asdict(case)
        if i == 0 and variant == "missing":
            completed = None
        if i == 0 and variant == "mismatch":
            setup = asdict(Case("other"))
        return Trial(completed, setup=setup)

    results = list(teach_sandbox("v0", [plan(), plan("two")], train, observe))
    assert results[0].measurements[0].paired == decision
    assert results[0].next_baseline == selected
    assert calls == [("v0", ["one-train"]), (selected, ["two-train"])]


def test_leakage_rejected_before_training():
    first = plan()
    second = Round((first.holdout[0].cases[0],), plan("two").holdout)

    def never(*args):
        pytest.fail("invalid schedule must be detected before learning or evaluation")

    with pytest.raises(ValueError, match="excluded from development"):
        list(teach_sandbox("v0", (first, second), never, never))
    with pytest.raises(ValueError, match="fresh"):
        list(teach_sandbox("v0", (first, first), never, never))


def test_every_required_condition_must_pass():
    round_ = plan()
    second = Suite("shifted", plan("shift").holdout[0].cases, 0.7)

    def observe(case, policy):
        return Trial(policy == "v1" and case.id.startswith("one"), setup=asdict(case))

    (result,) = teach_sandbox(
        "v0",
        [Round(round_.development, (*round_.holdout, second))],
        lambda *_: "v1",
        observe,
    )
    assert [m.passes for m in result.measurements] == [True, False]
    assert result.next_baseline == "v0"
