"""Reinforcement learning for stacking on Antioch: train the network policy on fast one-step episodes, then compare it with version 0 on the full arm."""

import antioch

CONFIG = antioch.SimulationConfig(
    physics_dt=1 / 120,
    render_dt=1 / 120,
    viewport_updates=False,
    extensions=["isaacsim.asset.importer.urdf"],
)


def build(out, speed=1.0, seed=0):
    import random

    import omni.log

    from robot_loop.adapters.isaac.body import SimBody, SimCell

    omni.log.get_log().set_channel_level(
        "omni.physx.plugin", omni.log.Level.ERROR, omni.log.SettingBehavior.OVERRIDE
    )
    return SimBody(SimCell(), out=out, speed=speed, rng=random.Random(seed))


@antioch.scenario(tags=["lrmate", "rl"], capture=False, config=CONFIG)
def rl_train(
    run: antioch.ScenarioRun,
    episodes: int = antioch.param(
        3000, ge=64, le=20000, description="One-step stack episodes to train on"
    ),
    batch: int = antioch.param(
        64, ge=8, le=1024, description="Episodes per policy update"
    ),
    seed: int = 1,
    version: int = antioch.param(1, ge=1, description="The policy version to save"),
    test: int = antioch.param(
        300,
        ge=0,
        description="Episodes each for version 0 and the trained mean policy afterwards",
    ),
) -> None:
    """Trains the Gaussian policy with clipped policy gradients on FastStack, then tests its mean against no corrections."""
    import json
    import random
    import time
    from collections import Counter
    from pathlib import Path

    from robot_loop.adapters import net_policy
    from robot_loop.adapters.isaac.fast import FastStack
    from robot_loop.adapters.robot import calibration
    from robot_loop.application.train_bandit import train
    from robot_loop.domain import bandit

    out = Path("outputs/rl") / run.scenario_run_id
    out.mkdir(parents=True, exist_ok=True)
    env = FastStack(
        build(out / "shots", seed=seed + 1),
        calibration.load("calibration/robot.json").stack,
        random.Random(seed),
    )
    learner = net_policy.Learner(seed=seed)
    rows_path = out / "episodes.jsonl"

    def keep(row):
        with rows_path.open("a") as f:
            f.write(json.dumps(row) + "\n")

    started = time.time()
    curve = train(
        env.episode,
        learner.act,
        learner.learn,
        episodes,
        batch,
        keep=keep,
        say=lambda line: print(line, flush=True),
        cancelled=run.raise_if_cancelled,
    )
    wall = time.time() - started

    def test_run(act, label):
        env.rng = random.Random(seed + 1000)
        rows = [env.episode(act) for _ in range(test)]
        outcomes = Counter(r["outcome"] for r in rows)
        by_level = {
            lv: f"{sum(r['outcome'] == 'placed' for r in rows if r['level'] == lv)}/{sum(r['level'] == lv for r in rows)}"
            for lv in range(bandit.LEVELS)
        }
        print(f"  {label}: {dict(outcomes)}", flush=True)
        return {
            "placed": outcomes["placed"] / max(1, test),
            "outcomes": dict(outcomes),
            "placed_by_level": by_level,
        }

    zero = test_run(lambda obs: [0.0] * bandit.ACTIONS, "version 0")
    trained = test_run(learner.net.mean, f"version {version}")

    net_policy.save(learner.net, out / f"v{version}.pt")
    (out / f"v{version}.json").write_text(
        json.dumps(
            {
                "version": version,
                "trained_on": [f"antioch:{run.scenario_run_id}"],
                "hover_mm": 50.0,
                "default": {"dx": 0.0, "dy": 0.0, "angle": 0.0, "press": 0.0},
                "corrections": {},
                "network": f"v{version}.pt",
            },
            indent=2,
        )
        + "\n"
    )
    (out / "curve.json").write_text(json.dumps(curve, indent=1))
    size = (out / f"v{version}.pt").stat().st_size
    run.add_results(
        {
            "episodes": episodes,
            "seconds_per_episode": wall / episodes,
            "curve": curve,
            "test_version_0": zero,
            f"test_version_{version}": trained,
            "policy_bytes": size,
        }
    )
    run.check("the policy fits in 500 kB", size < 500_000, detail=f"{size} bytes")
    run.check(
        "the trained policy places more steps than version 0",
        trained["placed"] > zero["placed"],
        detail=f"{trained['placed']:.3f} against {zero['placed']:.3f}",
    )
    for name in (f"v{version}.pt", f"v{version}.json", "curve.json", "episodes.jsonl"):
        run.add_artifact(out / name, name=name, description=f"Training output {name}")


@antioch.scenario(tags=["lrmate", "rl"], capture=False, config=CONFIG)
def rl_stack_eval(
    run: antioch.ScenarioRun,
    cycles: int = antioch.param(
        10,
        ge=1,
        le=200,
        description="Stack runs per policy, each followed by an unstack run",
    ),
    seed: int = 1,
    version: int = antioch.param(
        1, ge=1, description="The network policy in policies/ to compare with version 0"
    ),
    speed: float = antioch.param(
        5.0, ge=0.5, le=10.0, description="Move speed as a multiple of 100 mm/s"
    ),
) -> None:
    """The full arm builds towers with version 0 and with the network policy, from the same layouts and camera errors."""
    import random
    from collections import defaultdict
    from pathlib import Path

    from robot_loop.adapters import block_file, local, net_policy
    from robot_loop.adapters.isaac.fast import measured_bias
    from robot_loop.adapters.robot import calibration
    from robot_loop.application.stack_run import run_cycles
    from robot_loop.domain import stack
    from robot_loop.domain.policy import Policy

    out = Path("outputs/rl-eval") / run.scenario_run_id
    body = build(out / "shots", speed=speed, seed=seed + 1)
    cal = calibration.load("calibration/robot.json")
    tower = stack.Tower(stack.ORDER, cal.stack, cal.targets, block_file.load())
    policies = {
        0: Policy(version=0),
        version: net_policy.load(f"policies/v{version}.json"),
    }
    results = {}
    for v, policy in policies.items():
        rng = random.Random(seed)
        body.rng = random.Random(seed + 1)
        body.camera_error = measured_bias(rng)
        rows = out / f"v{v}" / "runs" / "sim" / f"{run.scenario_run_id}.jsonl"
        sink = local.Folder(out / f"v{v}" / "telemetry")

        def publish(t, rows=rows, sink=sink):
            from robot_loop.application.publish import publish_telemetry

            publish_telemetry(sink, t)
            local.append_rows(rows, [t.episode])

        def reset(why: str, rng=rng) -> bool:
            print(f"  reset: {why}", flush=True)
            body.scatter(tower.free, rng)
            body.camera_error = measured_bias(rng)
            return True

        body.scatter(tower.free, rng)
        print(f"version {v}", flush=True)
        episodes = run_cycles(
            body,
            policy,
            tower,
            cycles,
            "sim",
            publish,
            rng,
            reset,
            0.0,
            f"sim-{run.scenario_run_id}-v{v}",
            say=lambda line: print(line, flush=True),
            cancelled=run.raise_if_cancelled,
            truth=body.truth,
        )
        by_level = defaultdict(list)
        for ep in episodes:
            by_level[f"{ep.task}@{ep.level}"].append(ep.reward)
        results[f"version_{v}"] = {
            "stack_rate": stack.stack_rate(episodes, len(stack.ORDER)),
            "stack_runs": len({ep.stack_id for ep in episodes if ep.task == "stack"}),
            "steps": len(episodes),
            "placed_by_level": {
                k: f"{sum(r)}/{len(r)}" for k, r in sorted(by_level.items())
            },
        }
    run.add_results(results)
    run.check(
        f"version {version} stacks at least as often as version 0",
        results[f"version_{version}"]["stack_rate"]
        >= results["version_0"]["stack_rate"],
        detail=f"{results[f'version_{version}']['stack_rate']:.2f} against {results['version_0']['stack_rate']:.2f}",
    )
