"""Tabular Q-learning for episodic tasks with finite observations and actions."""

import random
from collections import Counter

from robot_loop.domain.triage import wilson

EXPLORATION = 0.2
LEARNING_RATE = 0.18
DISCOUNT = 0.9


def rollout(env, goal, values, seed, learn=False):
    rng = random.Random(seed)
    total = 0.0
    steps = 0
    while True:
        state = env.observe(goal)
        actions = env.actions()
        scores = [values.get((state, a), 0.0) for a in actions]
        if learn and rng.random() < EXPLORATION:
            action = rng.choice(actions)
        else:
            action = rng.choice(
                [a for a, q in zip(actions, scores, strict=True) if q == max(scores)]
            )
        reward, done = env.act(goal, action)
        if learn:
            future = 0.0
            if not done:
                successor = env.observe(goal)
                future = max(values.get((successor, a), 0.0) for a in env.actions())
            key = state, action
            old = values.get(key, 0.0)
            values[key] = old + LEARNING_RATE * (reward + DISCOUNT * future - old)
        steps += 1
        total += reward
        if done:
            return steps, total


def fit(fixture, values, start, stop):
    steps = 0
    for seed in range(start, stop):
        env = fixture(seed, False)
        count, _ = rollout(env, env.goal, values, seed + 80000, learn=True)
        steps += count
    return steps


def measure(fixture, score, baseline, values, holdout):
    conditions = {}
    for condition in ("nominal", "shifted"):
        trials = []
        for seed in holdout:
            shifted = condition == "shifted"
            row = {
                "seed": seed,
                "sensor_seed": seed + 40000,
                "action_seed": seed + 80000,
                "candidate_first": bool(seed % 2),
            }
            arms = (("baseline", baseline), ("candidate", values))
            for arm, policy in reversed(arms) if row["candidate_first"] else arms:
                env = fixture(seed, shifted)
                setup = env.setup()
                rollout(env, env.goal, policy, seed + 80000)
                evidence = env.evidence()
                verdict = score(env.goal, evidence)
                row[arm] = {
                    "setup": setup,
                    "completed": verdict == "complete",
                    "reason": verdict,
                    "evidence": evidence,
                }
            if row["baseline"]["setup"] != row["candidate"]["setup"]:
                raise ValueError("paired initial conditions differ")
            trials.append(row)
        rates = {}
        for arm in ("baseline", "candidate"):
            k = sum(r[arm]["completed"] for r in trials)
            rates[arm] = {"k": k, "n": len(trials), "ci95": wilson(k, len(trials))}
        paired = Counter(
            (r["baseline"]["completed"], r["candidate"]["completed"]) for r in trials
        )
        conditions[condition] = {
            "rates": rates,
            "candidate_only": paired[False, True],
            "baseline_only": paired[True, False],
            "trials": trials,
        }
    return conditions
