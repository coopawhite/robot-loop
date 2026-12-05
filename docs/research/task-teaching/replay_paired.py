"""Replay a pinned local teaching evaluation with the paired evaluator from PR #182."""

import argparse
import hashlib
import json
from dataclasses import asdict, dataclass
from pathlib import Path


@dataclass(frozen=True)
class Case:
    id: str
    setup: dict
    candidate_first: bool


def replay(path, digest, out):
    from robot_loop.application.paired import Trial, paired_trials

    from robot_loop.adapters import paired_report

    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError("evaluation revision mismatch")
    evaluation = json.loads(raw)
    for condition in ("nominal", "shifted"):
        rows = evaluation["conditions"][condition]["trials"]
        if [r["seed"] for r in rows] != list(range(20000, 20200)):
            raise ValueError("incomplete or unexpected holdout")

        def case(row, arm, condition=condition):
            return Case(
                str(row["seed"]),
                {
                    "condition": condition,
                    "seed": row["seed"],
                    "sensor_seed": row["sensor_seed"],
                    "action_seed": row["action_seed"],
                    "initial": row[arm]["setup"],
                },
                row["candidate_first"],
            )

        plan = [case(r, "baseline") for r in rows]
        data = {str(r["seed"]): r for r in rows}

        def observe(c, arm, data=data, case=case):
            row = data[c.id]
            observation = row[arm]
            return Trial(
                observation["completed"],
                observation["reason"],
                observation["evidence"],
                asdict(case(row, arm)),
            )

        output = out / f"{digest}-{condition}.json"
        paired_report.evaluate(
            output,
            plan,
            (200,),
            paired_trials(plan, "baseline", "candidate", observe),
            task=evaluation["task"],
            signal=evaluation["endpoint"],
            source="local fake replay",
            baseline=evaluation["baseline"],
            candidate=evaluation["candidate"],
            source_files={path.name: digest},
        )
        paired_report.show(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evaluation", type=Path)
    parser.add_argument("--sha256", required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    replay(args.evaluation, args.sha256, args.out)
