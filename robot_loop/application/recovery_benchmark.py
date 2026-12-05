"""Pair baseline and recovery on identical simulated cycle inputs."""

import random
from collections.abc import Callable
from dataclasses import asdict

from robot_loop.application.stack_run import stack_run
from robot_loop.domain.policy import Policy
from robot_loop.domain.stack import Tower
from robot_loop.domain.triage import wilson
from robot_loop.ports import Body

ARMS = ("baseline", "recovery")
METRICS = ("full_stack", "first_try_stack", "reset_requested")


def paired_cycles(
    tower: Tower,
    policy: Policy,
    cycles: int,
    seed: int,
    prepare: Callable[[int], tuple[Body, dict]],
    cancelled=lambda: None,
    *,
    reseat_supported: bool = False,
) -> list[dict]:
    rows = []
    for cycle in range(cycles):
        cycle_seed = seed * (1 << 32) + cycle
        order = ARMS if cycle % 2 == 0 else ARMS[::-1]
        for arm in order:
            cancelled()
            body, inputs = prepare(cycle_seed)
            rng = random.Random(cycle_seed)
            stack_steps, placed, stack_stop = stack_run(
                body,
                policy,
                tower,
                "stack",
                (),
                "sim",
                lambda _: None,
                rng,
                say=lambda _: None,
                cancelled=cancelled,
                benchmark_recovery=arm == "recovery",
                reseat_supported=reseat_supported,
            )
            unstack_steps, unstack_stop = [], ""
            full_stack = placed == tower.order and not stack_stop
            if full_stack:
                unstack_steps, _, unstack_stop = stack_run(
                    body,
                    policy,
                    tower,
                    "unstack",
                    placed,
                    "sim",
                    lambda _: None,
                    rng,
                    say=lambda _: None,
                    cancelled=cancelled,
                )
            rows.append(
                {
                    "cycle": cycle,
                    "cycle_seed": cycle_seed,
                    "arm": arm,
                    "inputs": inputs,
                    "full_stack": full_stack,
                    "first_try_stack": full_stack
                    and len(stack_steps) == len(tower.order),
                    "reset_requested": bool(stack_stop or unstack_stop),
                    "stack_stop": stack_stop,
                    "unstack_stop": unstack_stop,
                    "stack_steps": [asdict(ep) for ep in stack_steps],
                    "unstack_steps": [asdict(ep) for ep in unstack_steps],
                }
            )
    return rows


def summarise(rows: list[dict]) -> dict:
    n = len(rows) // 2
    results = {}
    for metric in METRICS:
        baseline = {
            row["cycle"]: row[metric] for row in rows if row["arm"] == "baseline"
        }
        recovery = {
            row["cycle"]: row[metric] for row in rows if row["arm"] == "recovery"
        }
        gains = sum(recovery[i] and not baseline[i] for i in baseline)
        losses = sum(baseline[i] and not recovery[i] for i in baseline)
        results[metric] = {
            "baseline": _rate(sum(baseline.values()), n),
            "recovery": _rate(sum(recovery.values()), n),
            "false_to_true": _rate(gains, n),
            "true_to_false": _rate(losses, n),
        }
    return results


def _rate(events: int, n: int) -> dict:
    return {
        "events": events,
        "n": n,
        "rate": events / n,
        "wilson_95": wilson(events, n),
    }
