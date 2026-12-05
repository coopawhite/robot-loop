"""Check action ranking and development fallback for optional grades."""

import pytest
from graded_trial import fit, select


@pytest.mark.parametrize(
    ("grades", "development", "expected"),
    [
        ((None, None), (False, True), "binary"),
        ((0.0, 0.0), (False, True), "binary"),
        ((0.0, 1.0), (True, True), "binary"),
        ((0.0, 1.0), (True, False), "binary"),
        ((0.0, 1.0), (False, True), "tie-break"),
    ],
)
def test_grades_change_policy_only_when_development_success_improves(
    grades, development, expected
):
    actions = (0, 1)
    training = {0: [{action: (False, grade) for action, grade in zip(actions, grades)}]}
    dev = {
        0: [{action: (success, None) for action, success in zip(actions, development)}]
    }
    assert select(fit(training, actions), dev) == expected
