"""Train or evaluate an immutable teaching candidate on the two local fake tasks."""

import argparse
import hashlib
import inspect
import platform
from pathlib import Path

from robot_loop.adapters import teaching_candidates as storage
from robot_loop.adapters.fake import teaching_tasks
from robot_loop.application import teaching
from robot_loop.domain.teaching_score import score_reach

TASKS = {
    "sorting": (
        teaching_tasks.Sort,
        teaching_tasks.score_sorting,
        "four released CAD footprints in assigned zones/v1",
    ),
    "reach": (
        teaching_tasks.Reach,
        score_reach,
        "last three true samples within 2 mm and speed <=1 mm/tick/v1",
    ),
}
HOLDOUT = range(20000, 20200)


def sources():
    root = Path(__file__).resolve().parents[2]
    paths = {Path(inspect.getfile(f)) for f in (teaching, teaching_tasks, score_reach)}
    paths.update(
        root / name
        for name in (
            "robot_loop/adapters/fake/world.py",
            "robot_loop/domain/sorting.py",
            "robot_loop/domain/moves.py",
            "vendor/lr_mate_starter/cell_model/blocks/blocks.json",
            "robot_loop/cmd/teach.py",
        )
    )
    return {
        p.relative_to(root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(paths)
    }


def train(args):
    fixture, _, endpoint = TASKS[args.task]
    values = {}
    start = 0
    generation = 1
    if args.base:
        parent, values = storage.load_candidate(args.policies, args.task, args.base)
        if parent["endpoint"] != endpoint:
            raise ValueError("parent endpoint mismatch")
        start = parent["training"]["stop"]
        generation = parent["generation"] + 1
    stop = start + args.episodes
    if args.episodes < 1 or stop > HOLDOUT.start:
        raise ValueError(
            "training must use a nonempty seed range below the fixed holdout"
        )
    steps = teaching.fit(fixture, values, start, stop)
    record = {
        "format": "teaching-q-v1",
        "task": args.task,
        "endpoint": endpoint,
        "generation": generation,
        "parent": args.base,
        "trained_on": [f"local:fake={args.episodes}"],
        "training": {
            "start": start,
            "stop": stop,
            "steps": steps,
            "condition": "nominal",
            "hyperparameters": {
                "learning_rate": teaching.LEARNING_RATE,
                "discount": teaching.DISCOUNT,
                "exploration": teaching.EXPLORATION,
            },
            "action_seed_offset": 80000,
            "sensor_seed_offset": 40000,
            "python": platform.python_version(),
            "sources": sources(),
        },
        "values": [[state, action, q] for (state, action), q in sorted(values.items())],
    }
    return storage.store(storage.candidate_dir(args.policies, args.task), record)


def evaluate(args):
    fixture, score, endpoint = TASKS[args.task]
    record, values = storage.load_candidate(args.policies, args.task, args.candidate)
    if record["endpoint"] != endpoint:
        raise ValueError("candidate endpoint mismatch")
    base_id = record["parent"]
    baseline = (
        storage.load_candidate(args.policies, args.task, base_id)[1] if base_id else {}
    )
    report = {
        "format": "teaching-evaluation-v1",
        "task": args.task,
        "endpoint": endpoint,
        "baseline": base_id or "empty-q-v1",
        "candidate": args.candidate,
        "source": "local:fake",
        "sources": sources(),
        "python": platform.python_version(),
    }
    report["conditions"] = teaching.measure(fixture, score, baseline, values, HOLDOUT)
    folder = args.runs / args.task / args.candidate
    digest = storage.store(folder, report)
    return folder / f"{digest}.json"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    fit = commands.add_parser("train")
    fit.add_argument("--episodes", type=int, default=2000)
    fit.add_argument("--base")
    measure = commands.add_parser("evaluate")
    measure.add_argument("--candidate", required=True)
    measure.add_argument("--runs", type=Path, default=Path("runs/teaching"))
    for command in (fit, measure):
        command.add_argument("--task", required=True, choices=TASKS)
        command.add_argument("--policies", type=Path, default=Path("policies"))
    args = parser.parse_args()
    try:
        print(train(args) if args.command == "train" else evaluate(args))
    except (ValueError, FileNotFoundError) as e:
        parser.error(str(e))


if __name__ == "__main__":
    main()
