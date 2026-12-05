"""Measure automatic baseline selection on two synthetic task fixtures."""

import json
from dataclasses import asdict, dataclass

from robot_loop.application.paired import Trial
from robot_loop.application.teaching_feedback import Round, Suite, teach_sandbox


@dataclass(frozen=True)
class Case:
    id: str
    observation: tuple[int, ...]
    goal: tuple[int, ...]
    candidate_first: bool


def demo(task, fixture, feedback, completed):
    def cases(round_index, split, n):
        return tuple(
            Case(
                f"{task}-{round_index}-{split}-{i}",
                *fixture(i, split == "holdout"),
                bool(i % 2),
            )
            for i in range(n)
        )

    rounds = tuple(
        Round(
            cases(i, "development", 8),
            (Suite("nominal", cases(i, "holdout", 16), 0.7),),
        )
        for i in range(2)
    )
    versions = {"v0": 0}
    training_baselines = []

    def train(baseline, development):
        training_baselines.append(baseline)
        name = f"v{len(versions)}"
        versions[name] = feedback(development)
        return name

    def observe(case, version):
        return Trial(completed(case, versions[version]), setup=asdict(case))

    results = [asdict(result) for result in teach_sandbox("v0", rounds, train, observe)]
    return {"training_baselines": training_baselines, "rounds": results}


def sort_fixture(i, holdout):
    goal = (i, i + 1) if i % 2 else (i + 1, i)
    return goal[::-1], goal


def sort_feedback(cases):
    return sum(case.observation != case.goal for case in cases) > len(cases) // 2


def sorted_both(case, reverse):
    return (case.observation[::-1] if reverse else case.observation) == case.goal


def reach_fixture(i, holdout):
    measured = (i + 5, i + 5, i + 5 + 3 * (holdout and i >= 8))
    return measured, (i,)


def reach_feedback(cases):
    return sum(case.goal[0] - case.observation[0] for case in cases) // len(cases)


def reached_and_held(case, offset):
    return all(abs(tick + offset - case.goal[0]) <= 1 for tick in case.observation)


if __name__ == "__main__":
    print(
        json.dumps(
            {
                "sorting": demo("sorting", sort_fixture, sort_feedback, sorted_both),
                "reach": demo("reach", reach_fixture, reach_feedback, reached_and_held),
            },
            indent=2,
        )
    )
