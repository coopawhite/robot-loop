"""Replay a pinned colour-sort experiment and generate synthetic dock traces."""

import argparse
import json
from dataclasses import asdict, dataclass
from hashlib import sha256
from pathlib import Path

from robot_loop.adapters import paired_report
from robot_loop.application.paired import Trial, paired_trials

SORT_REVISION = "38e8535428f7d76a6df50d3d2aadc050582aeabf"
SORT_FILES = {
    "cycles.jsonl": "e0109a83a195ccee4a97c97cff1ac06d602fefcd838068e6e780757ca631933e",
    "protocol.md": "7113fb2b96ba00172bc18f334423505d341ccfbeaf225a6e33a22cac98ec2424",
    "policy.json": "887e31b174598609706215507021ddc57667ea1417f5960fe4a374ab9c023b5a",
}


@dataclass(frozen=True)
class Case:
    id: str
    setup: dict
    candidate_first: bool = False


def sort_replay(directory, out):
    for name, digest in SORT_FILES.items():
        if sha256((directory / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"sorting source mismatch: {name}")
    rows = [
        json.loads(line)
        for line in (directory / "cycles.jsonl").read_text().splitlines()
    ]
    expected = {
        (condition, seed, arm)
        for condition in ("bias", "control")
        for seed in range(1000, 1120)
        for arm in (0, 1)
    }
    indexed = {(r["condition"], r["seed"], r["policy"]): r for r in rows}
    if len(indexed) != len(rows) or indexed.keys() != expected:
        raise ValueError(
            "sorting fixture does not contain exactly the preregistered trials"
        )
    for condition in ("bias", "control"):

        def spec(row):
            return {
                "seed": row["seed"],
                "noise_seed": row["seed"] + 10000,
                "condition": row["condition"],
                "scatter": row["scatter"],
            }

        plan = [
            Case(str(seed), spec(indexed[condition, seed, 0]))
            for seed in range(1000, 1120)
        ]

        def observe(case, policy, condition=condition):
            row = indexed[condition, int(case.id), policy]
            complete = row["camera"] == row["world"] == "sorted"
            if row["complete"] is not complete:
                raise ValueError(f"sorting endpoint disagrees with row {case.id}")
            actual = Case(case.id, spec(row))
            return Trial(
                complete,
                row["world"],
                {"camera": row["camera"], "world": row["world"]},
                asdict(actual),
            )

        path = out / f"sort-{condition}.json"
        paired_report.evaluate(
            path,
            plan,
            (120,),
            paired_trials(plan, 0, 1, observe),
            task="colour sort",
            signal="all four released footprints in their designated zones/v1",
            source="replayed local fake-world cycles",
            baseline={"version": 0},
            candidate={"version": 1, "policy_sha256": SORT_FILES["policy.json"]},
            source_revision=SORT_REVISION,
            source_files=SORT_FILES,
            case_provenance="preregistered holdout seeds; recorded baseline scatter checked against candidate scatter",
            recorded_order="each policy ran all layouts before the other policy",
        )
        paired_report.show(path)


def dock_replay(out):
    plan = [
        Case(
            str(i),
            {"required": ["north", "south"], "reserve": 10},
            candidate_first=bool(i % 2),
        )
        for i in range(16)
    ]

    def observe(case, policy):
        i = int(case.id)
        visits = ["north", "south"]
        returned, remaining = True, 12
        if policy == "baseline" and i not in (0, 1, 2, 12):
            visits = ["north"]
        if policy == "candidate":
            if i in (12, 15):
                returned = False
            if i in (13, 15):
                remaining = 4
            if i == 14:
                visits = ["south"]
        complete = (
            set(visits) == set(case.setup["required"])
            and returned
            and remaining >= case.setup["reserve"]
        )
        return Trial(
            complete,
            evidence={
                "inspected": visits,
                "returned": returned,
                "remaining": remaining,
            },
            setup=asdict(case),
        )

    path = out / "inspection.json"
    paired_report.evaluate(
        path,
        plan,
        (8, 16),
        paired_trials(plan, "baseline", "candidate", observe),
        task="inspection sortie",
        signal="inspect both zones and return with reserve/v1",
        source="synthetic traces",
        baseline="fixture/baseline",
        candidate="fixture/candidate",
    )
    paired_report.show(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sort-dir", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    sort_replay(args.sort_dir, args.out)
    dock_replay(args.out)


if __name__ == "__main__":
    main()
