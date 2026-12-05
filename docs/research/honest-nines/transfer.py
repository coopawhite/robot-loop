"""Replay a pinned colour-sort experiment and generate synthetic dock traces."""

import argparse
import gzip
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


TEACHING_REVISION = "3fc9b56258f7219901cbbb07d9d2c2fca0c12079"
TEACHING_FILES = {
    "trials.jsonl.gz": "e55665a12c695cdb8c8f916326fe3d89dea6ebd986f0f0fd32e037ab1e905ecb",
    "protocol.md": "8ce7ef5b8df7a47f3eedf10aa276d13fdf1708588ad1583fc88a2ecd3b05fcc5",
    "sorting-values.json": "733d0100ead829f1f7f04ae4d694e439edef6f610a8cd751e247b8d2c4ce0df9",
    "reach-values.json": "bdf1541ee63ea2f5bead8343966daea10dbfb5bbebb398e2defb77ff0b214f41",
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


def teaching_replay(directory, out):
    for name, digest in TEACHING_FILES.items():
        if sha256((directory / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"teaching source mismatch: {name}")
    with gzip.open(directory / "trials.jsonl.gz", "rt") as log:
        rows = [json.loads(line) for line in log]
    signals = {
        "sorting": "all four released footprints match the requested zones/v1",
        "reach": "three consecutive ticks within position and velocity limits/v1",
    }
    arms = ("baseline", "trained")
    seeds = range(20000, 20200)
    expected = {
        (task, shift, seed, arm)
        for task in signals
        for shift in (False, True)
        for seed in seeds
        for arm in arms
    }
    indexed = {(r["task"], r["shift"], r["seed"], r["policy"]): r for r in rows}
    if len(indexed) != len(rows) or indexed.keys() != expected:
        raise ValueError(
            "teaching fixture does not contain exactly the preregistered trials"
        )

    def setup(row):
        return {
            "task": row["task"],
            "shift": row["shift"],
            "goal": row["goal"],
            "seed": row["seed"],
            "action_seed": row["seed"] + 80000,
        }

    for task, signal in signals.items():
        for shift in (False, True):
            condition = "shifted" if shift else "nominal"
            plan = [
                Case(str(seed), setup(indexed[task, shift, seed, arms[0]]))
                for seed in seeds
            ]

            def observe(case, arm, task=task, shift=shift):
                row = indexed[task, shift, int(case.id), arm]
                return Trial(
                    row["verdict"] == "complete",
                    row["verdict"],
                    row["evidence"],
                    asdict(Case(case.id, setup(row))),
                )

            path = out / f"teaching-{task}-{condition}.json"
            paired_report.evaluate(
                path,
                plan,
                (200,),
                paired_trials(plan, *arms, observe),
                task=task,
                signal=signal,
                source="replayed local teaching study",
                baseline={"task": task, "version": "empty-table"},
                candidate={
                    "task": task,
                    "version": TEACHING_REVISION,
                    "artifact_sha256": TEACHING_FILES[f"{task}-values.json"],
                },
                source_revision=TEACHING_REVISION,
                source_files=TEACHING_FILES,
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
    parser.add_argument("--sort-dir", type=Path)
    parser.add_argument("--teaching-dir", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.sort_dir:
        sort_replay(args.sort_dir, args.out)
    if args.teaching_dir:
        teaching_replay(args.teaching_dir, args.out)
    dock_replay(args.out)


if __name__ == "__main__":
    main()
