"""Paired v0 observations and oracle scores for simulated one-step episodes."""

import math
import random
from dataclasses import asdict
from itertools import pairwise

from robot_loop.adapters.faults import Fault, FaultyObservation
from robot_loop.application.attempt import CameraLost, attempt
from robot_loop.domain.judge import judge
from robot_loop.domain.moves import CUP_GRIP
from robot_loop.ports import NoSheet

FAULTS = ("seal_leak", "carry_drop", "camera_dropout", "move_timeout", "camera_bias")


def trial(body, policy, seed, kind, rate, bias_mm, reset, truth, source="sim"):
    fault = Fault(kind, rate, random.Random(seed))
    body.fault = fault
    target, original = reset(seed)
    observed = FaultyObservation(body, fault, bias_mm)
    episode = None
    try:
        (block,) = observed.look()
        episode = attempt(observed, policy, block, target, source)
        reported = episode.outcome
    except (NoSheet, CameraLost):
        reported = "no_sheet"
    final = truth()
    oracle = judge(original, target, [final], original.top)
    return {
        "seed": seed,
        "requested_fault": kind,
        "injected_fault": kind if fault.fired else None,
        "draw": fault.draw,
        "effective_probability": fault.effective_probability,
        "initial_block": asdict(original),
        "target": asdict(target),
        "final_block": asdict(final),
        "reported": reported,
        "oracle": oracle,
        "episode": asdict(episode) if episode else None,
    }


def effect_observed(control, treated, bias_mm):
    """Verify the injected event changed the relevant observation or actuator state."""
    kind = treated["injected_fault"]
    episode = treated["episode"]
    if kind == "camera_dropout":
        return treated["reported"] == "no_sheet"
    if episode is None:
        return False
    moves = episode["moves"]
    if kind == "move_timeout":
        return len(moves) == 1 and moves[0]["answer"] == "timeout"
    if kind == "camera_bias":
        baseline = control["episode"]
        return baseline is not None and math.isclose(
            episode["block"]["x"] - baseline["block"]["x"], bias_mm, abs_tol=0.03
        )
    if kind == "seal_leak":
        return len(moves) >= 3 and not moves[2]["state"]["holding"]
    if kind == "carry_drop":
        return any(
            before["state"]["holding"]
            and not after["state"]["holding"]
            and after["to"][3] == CUP_GRIP
            for before, after in pairwise(moves)
        )
    return False


def wilson(count, total):
    if not total:
        return {"count": count, "n": total, "ci95": None}
    z = 1.959963984540054
    p = count / total
    denominator = 1 + z**2 / total
    centre = (p + z**2 / (2 * total)) / denominator
    half = z * math.sqrt(p * (1 - p) / total + z**2 / (4 * total**2)) / denominator
    return {
        "count": count,
        "n": total,
        "ci95": [max(0, centre - half), min(1, centre + half)],
    }


def scores(pairs):
    # Only failures on cases that placed without the fault establish attribution.
    exposed = [(base, fault) for base, fault in pairs if fault["injected_fault"]]
    failed = [
        fault
        for base, fault in exposed
        if base["oracle"] == "placed" and fault["oracle"] != "placed"
    ]
    detected = sum(row["reported"] != "placed" for row in failed)
    return {
        "injected": wilson(len(exposed), len(pairs)),
        "v0_placed": wilson(
            sum(base["oracle"] == "placed" for base, _ in pairs), len(pairs)
        ),
        "faulted_placed": wilson(
            sum(fault["oracle"] == "placed" for _, fault in pairs), len(pairs)
        ),
        "detected": wilson(detected, len(failed)),
        "silent_failure": wilson(len(failed) - detected, len(failed)),
        "recovered_after_detection": wilson(0, detected),
        "detected_and_recovered": wilson(0, len(failed)),
    }


def fake_study(samples, seed, port):
    """Exercise the same scoring with the loopback fake controller."""
    from robot_loop.adapters.fake.body import FakeBody
    from robot_loop.adapters.fake.world import World
    from robot_loop.adapters.local import load_policy
    from robot_loop.domain.model import Block, Target

    world = World([], bias=(6, 0), noise_mm=0)
    body = FakeBody(world, address=f"127.0.0.1:{int(port)}")
    policy = load_policy("policies/v0.json")

    def reset(case_seed):
        rng = random.Random(case_seed)
        block = Block(
            "yellow",
            "yellow_2x4",
            rng.uniform(-270, -200),
            rng.uniform(365, 400),
            0,
            38.4,
        )
        world.blocks, world.held = [block], None
        return Target(-165, 480), block

    def run(case_seed, kind, rate):
        return trial(
            body,
            policy,
            case_seed,
            kind,
            rate,
            12,
            reset,
            lambda: world.blocks[0],
            source="fake",
        )

    report = {}
    for kind in FAULTS:
        pairs = [
            (run(i, kind, 0), run(i, kind, 1)) for i in range(seed, seed + samples)
        ]
        report[kind] = {"scores": scores(pairs), "pairs": pairs}
    return report


if __name__ == "__main__":
    import argparse
    import json

    parser = argparse.ArgumentParser(
        description="Run the fault study against fake_robot.py on loopback."
    )
    parser.add_argument("--samples", type=int, default=20)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    print(json.dumps(fake_study(args.samples, args.seed, args.port), indent=2))
