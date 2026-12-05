"""Trains a policy on one-step episodes: run a batch with sampled actions, learn from it, repeat."""

from collections.abc import Callable

from robot_loop.domain import bandit


def train(
    episode: Callable[[Callable], dict],
    act: Callable[[list[float]], list[float]],
    learn: Callable[[list[dict]], dict],
    episodes: int,
    batch: int,
    keep: Callable[[dict], None] = lambda row: None,
    say: Callable[[str], None] = print,
    cancelled: Callable[[], None] = lambda: None,
    place_penalty: float = 0.0,
) -> list[dict]:
    """`episode(act)` runs one step and returns its row; returns one summary per batch with the mean reward and placed rate."""
    curve, rows = [], []
    for n in range(1, episodes + 1):
        cancelled()
        row = episode(act)
        cost = bandit.place_cost(row["action"])
        row = {
            **row,
            "task_reward": row["reward"],
            "place_cost": cost,
            "reward": row["reward"] - place_penalty * cost,
        }
        keep(row)
        rows.append(row)
        if len(rows) == batch or n == episodes:
            stats = learn(rows)
            point = {
                "episodes": n,
                "reward": round(sum(r["reward"] for r in rows) / len(rows), 4),
                "task_reward": round(sum(r["task_reward"] for r in rows) / len(rows), 4),
                "place_cost": round(sum(r["place_cost"] for r in rows) / len(rows), 4),
                "placed": round(
                    sum(r["outcome"] == "placed" for r in rows) / len(rows), 4
                ),
                **{k: v for k, v in stats.items() if k != "reward"},
            }
            curve.append(point)
            say(f"  {n} episodes: reward {point['reward']}, placed {point['placed']}")
            rows = []
    return curve
