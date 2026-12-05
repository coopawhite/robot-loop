"""Tabular Q-learning for episodic tasks with finite observations and actions."""

import random


def rollout(env, goal, values, seed, learn=False):
    rng = random.Random(seed)
    total = 0.0
    steps = 0
    while True:
        state = env.observe(goal)
        actions = env.actions()
        scores = [values.get((state, a), 0.0) for a in actions]
        if learn and rng.random() < 0.2:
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
            values[key] = old + 0.18 * (reward + 0.9 * future - old)
        steps += 1
        total += reward
        if done:
            return steps, total
