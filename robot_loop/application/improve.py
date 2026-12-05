"""One round of the closed loop on any scene: explore, train a candidate, evaluate both versions on the same layouts, keep the better."""

import random
from collections.abc import Callable
from dataclasses import dataclass

from robot_loop.application.stack_run import run_cycles
from robot_loop.domain import stack
from robot_loop.domain.model import Episode
from robot_loop.domain.policy import Policy
from robot_loop.ports import Scene


@dataclass(frozen=True)
class Round:
    kept: Policy  # the candidate when it beat the current version, else the current version
    candidate: Policy
    explored: list[Episode]
    current_eval: list[Episode]
    candidate_eval: list[Episode]

    @property
    def promoted(self) -> bool:
        return self.kept is self.candidate


def improve_round(
    body: Scene,
    policy: Policy,
    tower: stack.Tower,
    learn: Callable[[list[Episode], Policy], Policy],
    scatter: Callable[[random.Random], None],
    publish,
    seed: int,
    explore_cycles: int,
    eval_cycles: int,
    explore_mm: float,
    source: str,
    batch_id: str,
    say=print,
    choose=lambda task, seen, placed, step, images: (step, ""),
    cancelled=lambda: None,
    truth=lambda: None,
) -> Round:
    """`learn(explored, policy)` gives the candidate; each version's evaluation starts from the same seed, so both face the same layouts."""

    def cycles(p: Policy, n: int, rng: random.Random, mm: float, suite: str) -> list[Episode]:
        def reset(why: str) -> bool:
            say(f"  reset: {why}")
            scatter(rng)
            return True

        scatter(rng)
        return run_cycles(
            body, p, tower, n, source, publish, rng, reset, mm, f"{batch_id}-{suite}",
            say=say, choose=choose, cancelled=cancelled, truth=truth,
        )

    explored = cycles(policy, explore_cycles, random.Random(seed), explore_mm, "explore")
    candidate = learn(explored, policy)
    current_eval = cycles(policy, eval_cycles, random.Random(seed + 1), 0.0, f"eval-v{policy.version}")
    candidate_eval = cycles(candidate, eval_cycles, random.Random(seed + 1), 0.0, f"eval-v{candidate.version}")
    kept = candidate if stack.beats(candidate_eval, current_eval, len(tower.order)) else policy
    return Round(kept, candidate, explored, current_eval, candidate_eval)
