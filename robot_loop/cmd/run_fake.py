"""Runs rounds of evaluate, learn and retrain against the pretend arm, and prints success per version.

python vendor/lr_mate_starter/python/fake_robot.py --speed 50     (in another window)
uv run python -m robot_loop.cmd.run_fake --rounds 4 [--task stack] [--foundation] [--see | --vision-noise noise.json]
"""

import argparse
import json
import random
from collections import defaultdict
from datetime import UTC, datetime
from pathlib import Path
from uuid import uuid4

from robot_loop.adapters import block_file, local
from robot_loop.adapters.fake.body import FakeBody
from robot_loop.adapters.fake.camera import make_eyes
from robot_loop.adapters.fake.world import MEASURED_BIAS, MEASURED_SLOPE, World
from robot_loop.adapters.robot import calibration, cameras
from robot_loop.adapters.robot.body import CAMERA_NAMES
from robot_loop.application.batch import run_batch
from robot_loop.application.publish import Fanout, publish_telemetry
from robot_loop.application.stack_run import run_cycles
from robot_loop.cmd import wiring
from robot_loop.domain import perception, stack
from robot_loop.domain.foundation import train_foundation
from robot_loop.domain.learn import success_rate, train
from robot_loop.domain.policy import Policy

CALIBRATION = Path("calibration/fake.json")
SEEING_CALIBRATION = Path("calibration/robot.json")  # the sheet the camera files were fitted to


def level_rates(episodes) -> str:
    by_level = defaultdict(list)
    for ep in episodes:
        if ep.task == "stack":
            by_level[ep.level].append(ep.reward)
    return " ".join(f"L{lvl} {sum(r)}/{len(r)}" for lvl, r in sorted(by_level.items()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--task",
        choices=["place", "stack"],
        default="place",
        help="place moves one block per attempt; stack alternates stack and unstack runs",
    )
    ap.add_argument("--address", default="127.0.0.1:8080")
    ap.add_argument("--rounds", type=int, default=4)
    ap.add_argument(
        "--eval", type=int, default=20, help="attempts, or stack runs with --task stack"
    )
    ap.add_argument(
        "--learn",
        type=int,
        default=30,
        help="attempts, or stack runs with --task stack",
    )
    ap.add_argument("--explore-mm", type=float, default=10.0)
    ap.add_argument("--out", default="outputs/fake")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--publish", choices=["local", "r2"], default="local")
    ap.add_argument(
        "--camera-error",
        choices=["constant", "measured"],
        default="constant",
        help="measured adds the arm's tool offset and an error that varies with where the block is",
    )
    ap.add_argument("--foundation", action="store_true", help="share one camera correction across block kinds")
    ap.add_argument(
        "--see",
        action="store_true",
        help="render both cameras' pictures of the table and find the blocks in them with the real vision, on the real sheet",
    )
    ap.add_argument("--moved-mm", type=float, default=0.0, help="with --see, how far each camera has moved from its file")
    ap.add_argument("--noise", type=float, default=0.0, help="with --see, sensor noise in grey levels")
    ap.add_argument(
        "--vision-noise",
        type=Path,
        help="a noise file from look_eval --save or lrmate_look_check: each kind's measured bias, scatter and miss rate",
    )
    a = ap.parse_args()

    out = Path(a.out)
    policies, runs = out / "policies", out / "runs"
    if not list(policies.glob("v*.json")):
        local.save_policy(policies, Policy(version=0))
    rng = random.Random(a.seed)
    world = World(blocks=[], rng=rng)
    if a.camera_error == "measured":
        world.bias, world.slope = MEASURED_BIAS, MEASURED_SLOPE
    body = FakeBody(world, a.address)
    telemetry = local.Folder(out / "telemetry")
    remote = wiring.r2() if a.publish == "r2" else None
    sink = Fanout((remote, telemetry)) if remote is not None else telemetry
    cal = calibration.load(SEEING_CALIBRATION if a.see else CALIBRATION)
    if a.vision_noise:
        world.vision_noise = perception.from_dict(json.loads(a.vision_noise.read_text()))
    if a.see:
        setups = [cameras.load(cameras.path_for(n)) for n in CAMERA_NAMES if cameras.path_for(n).exists()]
        world.eyes = make_eyes(cal, setups, block_file.load(), rng, a.moved_mm, a.noise)
    tower = stack.Tower(stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park)

    def scatter(reason: str) -> bool:
        print(f"  reset: {reason}")
        body.scatter(tower.free, rng)
        return True

    print(f"{'version':>7}  {'eval success':>12}  corrections")
    for _ in range(a.rounds):
        policy = local.load_policy(local.latest_policy(policies))
        batch = f"fake-{datetime.now(UTC):%Y%m%d-%H%M%S}-{uuid4().hex[:8]}-v{policy.version}"
        for suite, n, explore_mm in (
            ("eval", a.eval, 0.0),
            ("learn", a.learn, a.explore_mm),
        ):
            rows = runs / f"v{policy.version}-{suite}.jsonl"
            if a.task == "stack":

                def publish(t, rows=rows):
                    publish_telemetry(sink, t)
                    local.append_rows(rows, [t.episode])

                body.scatter(tower.free, rng)
                done = run_cycles(
                    body,
                    policy,
                    tower,
                    n,
                    "fake",
                    publish,
                    rng,
                    scatter,
                    explore_mm,
                    f"{batch}-{suite}",
                )
            else:
                done = run_batch(
                    body,
                    policy,
                    n,
                    rng,
                    explore_mm,
                    sink,
                    "fake",
                    keep=lambda ep, rows=rows: local.append_rows(rows, [ep]),
                    batch_id=f"{batch}-{suite}",
                )
            wiring.finish_run(telemetry, done, remote)
            if suite == "eval":
                shown = {
                    ("shared" if k == "*" else k): (round(c.dx, 1), round(c.dy, 1))
                    for k, c in policy.corrections.items()
                }
                rate = (
                    f"{stack.stack_rate(done, len(tower.order)):.0%} stacked, {level_rates(done)}"
                    if a.task == "stack"
                    else f"{success_rate(done):.0%}"
                )
                print(f"{policy.version:>7}  {rate:>12}  {shown}")
        files = tuple(sorted(str(p) for p in runs.glob("*.jsonl")))
        learn = train_foundation if a.foundation else train
        local.save_policy(policies, learn(local.read_rows(runs), policy, files))


if __name__ == "__main__":
    main()
