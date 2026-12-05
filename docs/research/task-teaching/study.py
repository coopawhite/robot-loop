"""Train and measure two local tasks with the same teaching procedure."""

import argparse
import gzip
import json
from collections import Counter
from pathlib import Path

from robot_loop.adapters.fake.teaching_tasks import Reach, Sort
from robot_loop.adapters.fake.teaching_tasks import score_sorting as score_sort
from robot_loop.application.teaching import rollout
from robot_loop.domain.teaching_score import score_reach
from robot_loop.domain.triage import wilson


def study(out):
    out.mkdir(parents=True, exist_ok=True)
    summary = {}
    with gzip.open(out / "trials.jsonl.gz", "wt") as log:
        for name, fixture, score in (
            ("sorting", Sort, score_sort),
            ("reach", Reach, score_reach),
        ):
            values = {}
            train_steps = 0
            for seed in range(2000):
                env = fixture(seed, False)
                steps, _ = rollout(env, env.goal, values, seed + 80000, learn=True)
                train_steps += steps
            summary[name] = {
                "training_steps": train_steps,
                "learned_entries": len(values),
            }
            table = [
                [state, action, value]
                for (state, action), value in sorted(values.items())
            ]
            (out / f"{name}-values.json").write_text(json.dumps(table) + "\n")
            for shift in (False, True):
                condition = "shifted" if shift else "nominal"
                paired = []
                for version, policy in (("baseline", {}), ("trained", values)):
                    results = []
                    steps_total = 0
                    failures = Counter()
                    for seed in range(20000, 20200):
                        env = fixture(seed, shift)
                        steps, feedback = rollout(env, env.goal, policy, seed + 80000)
                        evidence = env.evidence()
                        verdict = score(env.goal, evidence)
                        results.append(verdict == "complete")
                        steps_total += steps
                        failures[verdict] += 1
                        print(
                            json.dumps(
                                {
                                    "task": name,
                                    "shift": shift,
                                    "policy": version,
                                    "seed": seed,
                                    "goal": env.goal,
                                    "feedback": feedback,
                                    "verdict": verdict,
                                    "evidence": evidence,
                                }
                            ),
                            file=log,
                        )
                    paired.append(results)
                    summary[name][f"{condition}_{version}"] = {
                        "completed": sum(results),
                        "ci95": wilson(sum(results), len(results)),
                        "steps": steps_total,
                        "verdicts": dict(failures),
                    }
                pairs = list(zip(*paired, strict=True))
                summary[name][f"{condition}_pairs"] = [
                    pairs.count((False, True)),
                    pairs.count((True, False)),
                ]
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    study(parser.parse_args().output)
