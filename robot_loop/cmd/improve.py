"""Runs the closed loop on the pretend arm: each round explores, trains, evaluates both versions and keeps the better one.

uv run python -m robot_loop.cmd.improve --rounds 3 [--planner claude|grok --instruction TEXT] [--address HOST:PORT] [--camera-error measured|real]
"""

import argparse
import random
from dataclasses import replace
from datetime import UTC, datetime
from pathlib import Path

from robot_loop.adapters import block_file, local, vla
from robot_loop.adapters.fake.body import FakeBody
from robot_loop.adapters.fake.world import (
    MEASURED_BIAS,
    MEASURED_SLOPE,
    World,
    real_cup_error,
)
from robot_loop.adapters.isaac.body import real_camera
from robot_loop.adapters.robot import calibration
from robot_loop.application.improve import improve, improve_round
from robot_loop.application.plan import vla_choice, vla_order
from robot_loop.application.publish import publish_telemetry
from robot_loop.cmd import wiring
from robot_loop.domain import stack
from robot_loop.domain.learn import train
from robot_loop.domain.policy import Policy

INSTRUCTION = "Build a tower: the two tall khaki bricks at the bottom, then the two yellow bricks on top."


def rate(eps, levels: int) -> str:
    steps = [ep for ep in eps if ep.task == "stack"]
    return f"{stack.stack_rate(eps, levels):.0%} stacked ({sum(ep.reward for ep in steps)}/{len(steps)} steps)"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--address", default="127.0.0.1:8080")
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--explore", type=int, default=10, help="stack and unstack cycles to learn from per round")
    ap.add_argument("--eval", type=int, default=10, help="stack and unstack cycles per version per round")
    ap.add_argument("--explore-mm", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", help="folder for policies, candidates, rows and bundles; outputs/improve-PLANNER by default")
    ap.add_argument("--publish", choices=["local", "r2"], default="local")
    ap.add_argument("--camera-error", choices=["constant", "measured", "real"], default="constant", help="real is the real arm: its camera error, look noise, cup offset and grip press")
    ap.add_argument("--camera-seed", type=int, default=1, help="draws the real camera and cup error, fixed across runs")
    ap.add_argument("--planner", choices=["rule", *vla.PLANNERS], default="rule", help="claude and grok run your local CLI headless")
    ap.add_argument("--planner-model", default="", help="the model the CLI uses; its own default when empty")
    ap.add_argument("--instruction", default=INSTRUCTION, help="what the planner builds")
    a = ap.parse_args()

    out = Path(a.out or f"outputs/improve-{a.planner}")
    policies, candidates, rows = out / "policies", out / "candidates", out / "runs" / "fake.jsonl"
    if not list(policies.glob("v*.json")):
        local.save_policy(policies, Policy(version=0))
    world = World(blocks=[])
    if a.camera_error == "measured":
        world.bias, world.slope = MEASURED_BIAS, MEASURED_SLOPE
    body = FakeBody(world, a.address)
    if a.camera_error == "real":
        arm, draw = calibration.load(Path("calibration/robot.json")), random.Random(a.camera_seed)
        (world.bias, look), off = real_camera(draw), real_cup_error(draw)
        world.noise_mm, world.turns, body.cup_offset, body.grip_press_mm = max(look), True, arm.cup_offset, arm.grip_press
        world.cup = (arm.cup_offset[0] + off[0], arm.cup_offset[1] + off[1])
    sink = wiring.remote() if a.publish == "r2" else local.Folder(out / "telemetry")
    cal = calibration.load(Path("calibration/fake.json"))
    tower = stack.Tower(stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park)

    choose = lambda task, seen, placed, step, images: (step, "")
    if a.planner != "rule":
        model = vla.CliVision(a.planner, a.planner_model)
        tower = replace(tower, order=vla_order(model, a.instruction, tower.kinds))
        print(f"{a.planner} tower order: {', '.join(tower.order)}", flush=True)
        choose = vla_choice(model, a.instruction, tower, a.planner, say=lambda _: None)

    def publish(t):
        publish_telemetry(sink, t)
        local.append_rows(rows, [t.episode])

    def prepare(s: int):
        world.rng = random.Random(s)
        body.scatter(tower.free, random.Random(s))

    history = local.read_rows(rows.parent) if rows.exists() else []
    levels = len(tower.order)

    def run_round(n, policy, version):
        def learn(explored, old):
            return train(history + explored, old, (str(rows),))

        batch = f"improve-{a.planner}-{datetime.now(UTC):%Y%m%d-%H%M%S}-v{policy.version}"
        r = improve_round(
            body, policy, tower, learn, prepare, publish, a.seed + n, a.explore, a.eval, a.explore_mm, "fake", batch,
            version, say=lambda _: None, choose=choose,
        )
        history.extend(r.explored + r.current_eval + r.candidate_eval)
        verdict = f"kept v{version}" if r.promoted else f"dropped v{version}, keeping v{policy.version}"
        print(f"{a.planner} round {n + 1}: v{policy.version} {rate(r.current_eval, levels)} vs v{version} {rate(r.candidate_eval, levels)}: {verdict}", flush=True)
        return r

    def save(candidate, kept):
        local.save_policy(candidates, candidate)
        if kept:
            local.save_policy(policies, candidate)

    current = local.load_policy(local.latest_policy(policies))
    improve(a.rounds, current, run_round, lambda: local.next_version(policies, candidates), save)
    print(f"{a.planner} newest kept version: {local.latest_policy(policies)}; every candidate is in {candidates}")


if __name__ == "__main__":
    main()
