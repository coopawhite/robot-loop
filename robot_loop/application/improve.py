"""The closed loop on any scene: explore, train a candidate, evaluate both versions on the same prescribed cycles, keep the better."""

import random
from collections.abc import Callable
from dataclasses import dataclass, replace

from robot_loop.application.stack_run import run_cycles
from robot_loop.domain import stack
from robot_loop.domain.model import Episode
from robot_loop.domain.policy import Policy
from robot_loop.ports import Scene

MAX_CYCLES = 500  # explore and eval cycle seeds of one round never overlap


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


def cycle_seeds(seed: int, explore: int, evaluate: int) -> tuple[list[int], list[int]]:
    """The seed of each explore cycle and each eval cycle of a round; raises ValueError past MAX_CYCLES."""
    if max(explore, evaluate) > MAX_CYCLES:
        raise ValueError(f"a round runs at most {MAX_CYCLES} explore and {MAX_CYCLES} eval cycles")
    return [seed * 2 * MAX_CYCLES + k for k in range(explore)], [seed * 2 * MAX_CYCLES + MAX_CYCLES + k for k in range(evaluate)]


def improve_round(
    body: Scene,
    policy: Policy,
    tower: stack.Tower,
    learn: Callable[[list[Episode], Policy], Policy],
    prepare: Callable[[int], None],
    publish,
    seed: int,
    explore_cycles: int,
    eval_cycles: int,
    explore_mm: float,
    source: str,
    batch_id: str,
    version: int,
    say=print,
    choose=lambda task, seen, placed, step, images: (step, ""),
    cancelled=lambda: None,
    truth=lambda: None,
) -> Round:
    """`prepare(s)` sets the layout and the sensor noise that cycle seed `s` prescribes, before every cycle of every
    suite, so each version's kth eval cycle starts from the same scene whatever happened before; the candidate is
    `learn(explored, policy)` numbered `version`."""

    def suite(p: Policy, seeds: list[int], mm: float, name: str) -> list[Episode]:
        out = []
        for s in seeds:
            prepare(s)
            out += run_cycles(
                body, p, tower, 1, source, publish, random.Random(s), lambda why: say(f"  stopped: {why}") or False,
                mm, f"{batch_id}-{name}", say=say, choose=choose, cancelled=cancelled, truth=truth,
            )
        return out

    explore_seeds, eval_seeds = cycle_seeds(seed, explore_cycles, eval_cycles)
    explored = suite(policy, explore_seeds, explore_mm, "explore")
    candidate = replace(learn(explored, policy), version=version)
    current_eval = suite(policy, eval_seeds, 0.0, f"eval-v{policy.version}")
    candidate_eval = suite(candidate, eval_seeds, 0.0, f"eval-v{candidate.version}")
    kept = candidate if stack.beats(candidate_eval, current_eval, len(tower.order)) else policy
    return Round(kept, candidate, explored, current_eval, candidate_eval)


def improve(
    rounds: int,
    policy: Policy,
    run_round: Callable[[int, Policy, int], Round],
    next_version: Callable[[], int],
    save: Callable[[Policy, bool], None],
) -> list[Round]:
    """`rounds` rounds from `policy`; each candidate gets a fresh `next_version()` and is saved with whether it was kept,
    so no two evaluated candidates share a version. `run_round(n, current, version)` runs round n."""
    out = []
    for n in range(rounds):
        r = run_round(n, policy, next_version())
        save(r.candidate, r.promoted)
        out.append(r)
        policy = r.kept
    return out
