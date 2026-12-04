"""Runs rounds of evaluate, learn and retrain against the pretend arm, and prints success per version.

python vendor/lr_mate_starter/python/fake_robot.py --speed 50     (in another window)
uv run python -m robot_loop.cmd.run_fake --rounds 4
"""

import argparse
import random
from datetime import UTC, datetime
from pathlib import Path

from robot_loop.adapters import local
from robot_loop.adapters.fake.body import FakeBody
from robot_loop.adapters.fake.world import World
from robot_loop.application.batch import run_batch
from robot_loop.cmd import wiring
from robot_loop.domain.learn import success_rate, train
from robot_loop.domain.policy import Policy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rounds", type=int, default=4)
    ap.add_argument("--eval", type=int, default=20)
    ap.add_argument("--learn", type=int, default=30)
    ap.add_argument("--explore-mm", type=float, default=10.0)
    ap.add_argument("--out", default="outputs/fake")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--publish", choices=["local", "r2"], default="local")
    a = ap.parse_args()

    out = Path(a.out)
    policies, runs = out / "policies", out / "runs"
    if not list(policies.glob("v*.json")):
        local.save_policy(policies, Policy(version=0))
    rng = random.Random(a.seed)
    body = FakeBody(World(blocks=[], rng=rng))
    sink = wiring.r2() if a.publish == "r2" else local.Folder(out / "telemetry")

    print(f"{'version':>7}  {'eval success':>12}  corrections")
    for _ in range(a.rounds):
        policy = local.load_policy(local.latest_policy(policies))
        batch = f"fake-{datetime.now(UTC):%Y%m%d-%H%M%S}-v{policy.version}"
        for suite, n, explore_mm in (("eval", a.eval, 0.0), ("learn", a.learn, a.explore_mm)):
            rows = runs / f"v{policy.version}-{suite}.jsonl"
            done = run_batch(body, policy, n, rng, explore_mm, sink, "fake",
                             keep=lambda ep, rows=rows: local.append_rows(rows, [ep]), batch_id=f"{batch}-{suite}")
            if suite == "eval":
                shown = {k: (round(c.dx, 1), round(c.dy, 1)) for k, c in policy.corrections.items()}
                print(f"{policy.version:>7}  {success_rate(done):>12.0%}  {shown}")
        files = tuple(sorted(str(p) for p in runs.glob("*.jsonl")))
        local.save_policy(policies, train(local.read_rows(runs), policy, files))


if __name__ == "__main__":
    main()
