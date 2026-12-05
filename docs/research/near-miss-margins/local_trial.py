"""Compare placement learners in paired, in-memory fake-world trials."""

import argparse
import math
import random
from dataclasses import asdict, replace
from pathlib import Path

from measure import rate

from robot_loop.adapters.block_file import load
from robot_loop.adapters.fake.world import (
    MEASURED_BIAS,
    MEASURED_SLOPE,
    World,
    by_kind,
    random_block,
)
from robot_loop.domain.judge import PLACED_MM, SEATED_MM, judge
from robot_loop.domain.learn import train, train_places
from robot_loop.domain.model import Episode, Target
from robot_loop.domain.moves import CUP_GRIP, CUP_LET_GO
from robot_loop.domain.policy import Policy, from_json, to_json

KINDS = by_kind(load())
TRAIN_TRIALS = 1200
TEST_TRIALS = 2000


def observed_margin(episode):
    if not episode.reward:
        return None
    target = episode.target
    same = [
        item
        for item in episode.seen
        if (item["kind"], item["colour"]) == (episode.block.kind, episode.block.colour)
    ]
    placed = min(
        same, key=lambda item: math.hypot(item["x"] - target.x, item["y"] - target.y)
    )
    horizontal = math.hypot(placed["x"] - target.x, placed["y"] - target.y)
    vertical = abs(placed["top"] - target.surface - KINDS[episode.block.kind].height)
    return 1 - max(horizontal / PLACED_MM, vertical / SEATED_MM)


def trial(seed, policy, noise, explore=0):
    rng = random.Random(seed)
    first, second = (random_block(rng, KINDS) for _ in range(2))
    first = replace(first, y=230)
    second = replace(second, y=400)
    world = World([first, second], KINDS, MEASURED_BIAS, MEASURED_SLOPE, noise, rng=rng)
    for level, true in enumerate((first, second)):
        world.rng = random.Random(seed * 4 + 2 * level)
        seen = min(
            world.seen(),
            key=lambda block: math.hypot(block.x - true.x, block.y - true.y),
        )
        target = Target(-205, 310, surface=level * first.top)
        pick = policy.correction(seen)
        pick = replace(
            pick,
            dx=pick.dx + rng.uniform(-explore, explore),
            dy=pick.dy + rng.uniform(-explore, explore),
        )
        place = policy.place(seen.kind, level)
        x, y = seen.x + pick.dx, seen.y + pick.dy
        cup_room = 1 - math.hypot(x - true.x, y - true.y) / KINDS[true.kind].cup_room
        world.arrived(x, y, true.top, CUP_GRIP)
        world.arrived(
            target.x + place.dx,
            target.y + place.dy,
            target.surface + true.top,
            CUP_LET_GO,
        )
        world.rng = random.Random(seed * 4 + 2 * level + 1)
        after = world.seen()
        outcome = judge(seen, target, after, true.top)
        episode = Episode(
            id=f"{seed}:{level}",
            source="fake",
            policy_version=policy.version,
            time="",
            block=seen,
            target=target,
            correction=pick,
            place=place,
            outcome=outcome,
            seen=[asdict(block) for block in after],
            truth=asdict(true),
            task="stack",
            level=level,
            stack_id=str(seed),
        )
        yield episode, cup_room
        if not episode.reward:
            break


def completed(rows):
    return len(rows) == 2 and bool(rows[-1][0].reward)


def report(label, rows):
    print(label, "completed:", rate(sum(map(completed, rows)), len(rows)))
    pairs = [
        (observed_margin(row[0][0]), not completed(row))
        for row in rows
        if len(row) == 2
    ]
    for near in (True, False):
        failures = [failed for margin, failed in pairs if (margin < 0.2) == near]
        print(
            label,
            f"second-step failures after near={near}:",
            rate(sum(failures), len(failures)),
        )
    failures = [
        (episode, margin)
        for row in rows
        for episode, margin in row
        if not episode.reward
    ]
    print(
        label,
        "failure with estimated pick outside cup radius:",
        rate(sum(margin < 0 for _, margin in failures), len(failures)),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--export", type=Path, help="Directory for the two simulator policies"
    )
    args = parser.parse_args()
    old = Policy(0)
    training = [
        episode for seed in range(TRAIN_TRIALS) for episode, _ in trial(seed, old, 2, 8)
    ]
    print("Training stacks:", TRAIN_TRIALS, "episodes:", len(training))
    baseline = train(training, old)

    def weight(episode):
        margin = observed_margin(episode)
        return 2.0 if margin is not None and margin < 0.2 else 1.0

    candidate = replace(
        baseline,
        corrections={**baseline.corrections, **train_places(training, old, weight)},
    )
    candidate = replace(candidate, version=2)
    policies = [to_json(policy) for policy in (baseline, candidate)]
    if args.export:
        args.export.mkdir(parents=True, exist_ok=True)
        for label, policy in zip(("153-current", "153-margin"), policies):
            (args.export / f"{label}.json").write_text(policy)
    baseline, candidate = map(from_json, policies)
    for index, noise in enumerate((0.5, 2.0)):
        print(f"Held-out camera noise SD: {noise} mm")
        seeds = range(10000 + TEST_TRIALS * index, 10000 + TEST_TRIALS * (index + 1))
        results = [
            [list(trial(seed, policy, noise)) for seed in seeds]
            for policy in (old, baseline, candidate)
        ]
        for label, rows in zip(("v0", "current", "margin-weighted"), results):
            report(label, rows)
        wins = losses = 0
        for control, treatment in zip(*results[1:]):
            wins += completed(treatment) and not completed(control)
            losses += completed(control) and not completed(treatment)
        print(
            "Candidate only:",
            rate(wins, TEST_TRIALS),
            "current only:",
            rate(losses, TEST_TRIALS),
            f"net: {(wins - losses) / TEST_TRIALS:+.2%}",
        )
        print("Candidate share of discordant pairs:", rate(wins, wins + losses))


if __name__ == "__main__":
    main()
