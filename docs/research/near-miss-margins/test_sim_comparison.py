"""Check the paired simulator report used to judge a candidate."""

import pytest

from sim.rl import paired_completion


@pytest.mark.parametrize(
    ("candidate", "current", "wins", "losses", "supported"),
    [
        ([True] * 20, [False] * 20, 20, 0, True),
        ([False, True], [True, False], 1, 1, False),
        ([False, True], [False, True], 0, 0, False),
    ],
)
def test_paired_completion(candidate, current, wins, losses, supported):
    result = paired_completion(candidate, current)
    assert result["wins"] == wins
    assert result["losses"] == losses
    assert result["n"] == len(candidate)
    assert result["gain"] == (wins - losses) / len(candidate)
    assert (result["gain_interval_95"][0] > 0) == supported
