from copy import deepcopy

import pytest

from robot_loop.adapters.fake.teaching_tasks import Sort
from robot_loop.adapters.fake.teaching_tasks import score_sorting as score_sort
from robot_loop.application.teaching import rollout
from robot_loop.domain.teaching_score import score_reach


class OneStep:
    def observe(self, goal):
        return goal

    def actions(self):
        return (1,)

    def act(self, goal, action):
        return 1, True


def test_training_updates_only_chosen_goal_action_and_evaluation_freezes_it():
    values = {("other", 1): 2.0}
    assert rollout(OneStep(), "goal", values, 0, learn=True) == (1, 1)
    assert values == {("other", 1): 2.0, ("goal", 1): 0.18}
    before = values.copy()
    rollout(OneStep(), "other", values, 0)
    assert values == before


@pytest.mark.parametrize("goal", [0, 1])
def test_sort_measurement_requires_requested_mapping_in_both_scenes(goal):
    env = Sort(5, False)
    for b in env.queue:
        env.act(goal, goal if b.colour == "yellow" else 1 - goal)
    evidence = env.evidence()
    assert score_sort(goal, evidence) == "complete"
    assert score_sort(1 - goal, evidence) == "wrong_colour_zone"
    missing = deepcopy(evidence)
    missing["seen"].pop()
    assert score_sort(goal, missing) == "inventory_mismatch"


@pytest.mark.parametrize(
    ("trace", "passed"),
    [
        ([(1, 0, 1, 0)] * 3, True),
        ([(1, 0, 1, 0)] * 2, False),
        ([(3, 0, 1, 0)] * 3, False),
        ([(1, 1.2, 1, 0)] * 3, False),
    ],
)
def test_reach_measurement_checks_true_position_speed_and_hold(trace, passed):
    assert (score_reach(0, {"trace": trace}) == "complete") == passed
