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
    camera: str = antioch.param("servo", description="The camera error: servo for the 8 to 12 mm marker bias, look for the look pipeline's 1.3 mm noise"),
) -> None:
    """Trains the Gaussian policy with clipped policy gradients on FastStack, then tests its mean against no corrections."""
    import json
    import random
    import time
    from collections import Counter
    from pathlib import Path

    from robot_loop.adapters import net_policy
    from robot_loop.adapters.isaac.fast import FastStack
    from robot_loop.adapters.isaac.fast import camera as camera_model
    from robot_loop.adapters.robot import calibration
    from robot_loop.application.train_bandit import train
    from robot_loop.domain import bandit

    out = Path("outputs/rl") / run.scenario_run_id
    out.mkdir(parents=True, exist_ok=True)
    cal = calibration.load("calibration/robot.json")
    bias, noise = camera_model(camera)
    body = build(out / "shots", seed=seed + 1)
    body.noise_mm = noise
    env = FastStack(body, cal.stack, cal.targets, random.Random(seed), bias=bias)
    learner = net_policy.Learner(seed=seed)
    rows_path = out / "episodes.jsonl"

    def keep(row):
        with rows_path.open("a") as f:
            f.write(json.dumps(row) + "\n")

    started = time.time()
    curve = train(
        lambda act: env.episode(act, learner.net.mean),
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
                "camera": camera,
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
            "camera": camera,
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
    cycles: int = antioch.param(10, ge=1, le=200, description="Stack runs per policy, each followed by an unstack run"),
    seed: int = 1,
    policy: str = antioch.param(
        "policies/v1.json", description="The network policy file to compare with version 0, or 'untrained'"
    ),
    tables: str = antioch.param("", description="Comma-separated table policy files to compare as well, such as policies/v3.json"),
    speed: float = antioch.param(5.0, ge=0.5, le=10.0, description="Move speed as a multiple of 100 mm/s"),
    camera: str = antioch.param("servo", description="The camera error: servo for the 8 to 12 mm marker bias, look for the look pipeline's 1.3 mm noise"),
) -> None:
    """The full arm builds towers with version 0, any table policies and the network policy, each cycle from the same layout and camera error."""
    import random
    import tarfile
    from collections import defaultdict
    from pathlib import Path

    from robot_loop.adapters import block_file, local, net_policy
    from robot_loop.adapters.isaac.fast import camera as camera_model
    from robot_loop.adapters.robot import calibration
    from robot_loop.application.publish import publish_telemetry
    from robot_loop.application.stack_run import run_cycles
    from robot_loop.domain import stack
    from robot_loop.domain.policy import Policy

    out = Path("outputs/rl-eval") / run.scenario_run_id
    bias, noise = camera_model(camera)
    body = build(out / "shots", speed=speed, seed=seed)
    cal = calibration.load("calibration/robot.json")
    tower = stack.Tower(stack.ORDER, cal.stack, cal.targets, block_file.load())
    net = (
        net_policy.NetPolicy(version=-1, net=net_policy.Gaussian())
        if policy == "untrained"
        else net_policy.load(policy)
    )
    versions = {"version_0": Policy(version=0)}
    for path in filter(None, (t.strip() for t in tables.split(","))):
        table = local.load_policy(path)
        versions[f"json_v{table.version}"] = table
    versions[f"net_v{net.version}"] = net
    episodes = {name: [] for name in versions}
    for cycle in range(cycles):
        for name, p in versions.items():
            rng = random.Random(seed * 1000 + cycle)
            body.rng = random.Random(seed * 1000 + cycle + 500)
            body.camera_error = bias(rng)
            body.noise_mm = noise
            body.scatter(tower.free, rng)
            rows = out / name / "runs" / "sim" / f"{run.scenario_run_id}.jsonl"
            sink = local.Folder(out / name / "telemetry")

            def publish(t, rows=rows, sink=sink):
                publish_telemetry(sink, t)
                local.append_rows(rows, [t.episode])

            print(f"cycle {cycle} {name}", flush=True)
            episodes[name] += run_cycles(
                body, p, tower, 1, "sim", publish, rng, lambda why: False, 0.0, f"sim-{run.scenario_run_id}-{name}",
                say=lambda line: print(line, flush=True), cancelled=run.raise_if_cancelled, truth=body.truth,
            )
    results = {}
    for name, eps in episodes.items():
        by_level = defaultdict(list)
        for ep in eps:
            by_level[f"{ep.task}@{ep.level}"].append(ep.reward)
        results[name] = {
            "stack_rate": stack.stack_rate(eps, len(stack.ORDER)),
            "stack_runs": len({ep.stack_id for ep in eps if ep.task == "stack"}),
            "steps": len(eps),
            "placed_by_level": {k: f"{sum(r)}/{len(r)}" for k, r in sorted(by_level.items())},
        }
    run.add_results(results)
    zero, trained = results["version_0"], results[f"net_v{net.version}"]
    run.check("every version runs every cycle", all(r["stack_runs"] == cycles for r in results.values()))
    run.check(
        "the network policy stacks at least as often as version 0",
        trained["stack_rate"] >= zero["stack_rate"],
        detail=f"{trained['stack_rate']:.2f} against {zero['stack_rate']:.2f}",
    )

    archive = out / "bundles.tar.gz"
    with tarfile.open(archive, "w:gz") as tar:
        for name in versions:
            tar.add(out / name, arcname=name)
    run.add_artifact(
        archive, name="bundles.tar.gz", description="Each version's telemetry bundles, with their pictures, and episode rows"
    )


def paired_completion(after: list[bool], before: list[bool]) -> dict:
    """Estimate the net gain using matched wins and losses."""
    from math import sqrt
    from statistics import NormalDist

    pairs = list(zip(after, before, strict=True))
    total = len(pairs)
    wins = sum(a and not b for a, b in pairs)
    losses = sum(b and not a for a, b in pairs)
    # Two 97.5% Wilson intervals give a Bonferroni-adjusted interval for the difference.
    z = NormalDist().inv_cdf(0.9875)

    def wilson(count):
        fraction = count / total
        scale = 1 + z**2 / total
        center = (fraction + z**2 / (2 * total)) / scale
        half = (
            z * sqrt(fraction * (1 - fraction) / total + z**2 / (4 * total**2)) / scale
        )
        return max(0.0, center - half), min(1.0, center + half)

    win_low, win_high = wilson(wins)
    loss_low, loss_high = wilson(losses)
    return {
        "wins": wins,
        "losses": losses,
        "n": total,
        "gain": (wins - losses) / total,
        "gain_interval_95": [win_low - loss_high, win_high - loss_low],
    }


@antioch.scenario(tags=["lrmate", "rl"], capture=False, config=CONFIG)
def rl_feedback_eval(
    run: antioch.ScenarioRun,
    seed: int = 23,
    episodes: int = antioch.param(512, ge=64, le=20000),
    development: int = antioch.param(96, ge=1, le=2000),
    holdout: int = antioch.param(192, ge=1, le=5000),
) -> None:
    """Compare the current shaped learner and binary training on matched stack steps."""
    import json
    import random
    from pathlib import Path

    import torch

    from robot_loop.adapters import net_policy
    from robot_loop.adapters.isaac.fast import FastStack, camera
    from robot_loop.adapters.robot import calibration
    from robot_loop.application.train_bandit import train
    from robot_loop.domain.bandit import ACTIONS

    out = Path("outputs/feedback-eval") / run.scenario_run_id
    out.mkdir(parents=True, exist_ok=True)
    cal = calibration.load("calibration/robot.json")
    bias, noise = camera("servo")
    body = build(out / "shots", seed=seed)
    body.noise_mm = noise
    env = FastStack(body, cal.stack, cal.targets, random.Random(seed), bias=bias)
    learners = {}
    rows = []

    def zero(_observation):
        return [0.0] * ACTIONS

    def step(act, mode, phase, index):
        phase_seed = {"train": 0, "development": 1, "holdout": 2}[phase]
        case_seed = seed * 1_000_000 + phase_seed * 100_000 + index
        env.rng = random.Random(case_seed)
        body.rng = random.Random(case_seed + 50_000)
        row = env.episode(act, tower_act=zero)
        passed = row["outcome"] == "placed"
        recorded = {
            **row,
            "case_seed": case_seed,
            "phase": phase,
            "mode": mode,
            "passed": passed,
        }
        rows.append(recorded)
        return {**row, "reward": float(passed)} if mode == "binary" else row

    for mode in ("binary", "current"):
        torch.manual_seed(seed)
        learner = learners[mode] = net_policy.Learner(seed=seed)
        indices = iter(range(episodes))
        train(
            lambda act, mode=mode, indices=indices: step(
                act, mode, "train", next(indices)
            ),
            learner.act,
            learner.learn,
            episodes,
            64,
            cancelled=run.raise_if_cancelled,
        )

    def evaluate(mode, phase, count):
        act = zero if mode == "v0" else learners[mode].net.mean
        outcomes = []
        for index in range(count):
            run.raise_if_cancelled()
            outcomes.append(step(act, mode, phase, index)["outcome"] == "placed")
        return outcomes

    development_counts = {
        mode: sum(evaluate(mode, "development", development)) for mode in learners
    }
    selected = max(learners, key=development_counts.__getitem__)
    test = {mode: evaluate(mode, "holdout", holdout) for mode in ("v0", *learners)}

    selected_vs_current = paired_completion(test[selected], test["current"])

    run.add_results(
        {
            "development": development_counts,
            "selected": selected,
            "training_episodes_per_arm": episodes,
            "holdout_placed": {mode: sum(outcomes) for mode, outcomes in test.items()},
            "holdout_n_per_arm": holdout,
            "current_vs_binary": paired_completion(test["current"], test["binary"]),
            "selected_vs_current": selected_vs_current,
            "holdout_improvement_supported": selected_vs_current["gain_interval_95"][0]
            > 0,
        }
    )
    path = out / "episodes.jsonl"
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))
    run.add_artifact(
        path,
        name=path.name,
        description="Training and matched development and holdout rows",
    )
