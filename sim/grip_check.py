"""Compare pre-carry grip checks on matching clean and injected-fault picks."""

import math
import random
from pathlib import Path
from statistics import median
from time import perf_counter

import antioch

from robot_loop.application.attempt import attempt
from robot_loop.domain.model import Target
from robot_loop.domain.moves import CUP_GRIP, CUP_OFF
from robot_loop.domain.policy import from_json
from sim.lrmate import CONFIG, KIT_CACHE, build


class InjectGripFault:
    """Suppress suction during seal or switch it off at vertical lift completion."""

    def __init__(self, body, fault):
        self.body = body
        self.fault = fault
        self.grip_moves = 0
        self.empty_carry = False

    def __getattr__(self, name):
        return getattr(self.body, name)

    def holding(self):
        return self.body.holding()

    def move(self, x, y, z, cup, angle):
        if cup == CUP_GRIP:
            self.grip_moves += 1
            if self.grip_moves == 3:
                self.empty_carry = not self.body.holding()
            if (self.fault == "seal" and self.grip_moves <= 2) or (
                self.fault == "lift" and self.grip_moves == 2
            ):
                cup = CUP_OFF
        return self.body.move(x, y, z, cup, angle)


def measure(body, initial, target, policy, fault, mode, seed, source):
    injected = InjectGripFault(body, fault)
    start = perf_counter()
    episode = attempt(injected, policy, initial, target, source, grip_check=mode)
    elapsed = perf_counter() - start
    checks = [move["grip_check"] for move in episode.moves if "grip_check" in move]
    return {
        "seed": seed,
        "fault": fault,
        "mode": mode,
        "outcome": episode.outcome,
        "empty_carry": injected.empty_carry,
        "intercepted": bool(checks),
        "grip_checks": checks,
        "retreat_arrived": (
            episode.moves[-1]["answer"] == "arrived" and episode.moves[-1]["to"][3] == CUP_OFF
            if checks else None
        ),
        "step_seconds": elapsed,
    }


def proportion(count, n):
    p, z = count / n, 1.96
    scale = 1 + z**2 / n
    centre = (p + z**2 / (2 * n)) / scale
    half = z * math.sqrt(p * (1 - p) / n + z**2 / (4 * n**2)) / scale
    return {"count": count, "n": n, "wilson95": [max(0, centre - half), min(1, centre + half)]}


def paired_timing(deltas):
    rng = random.Random(155)
    draws = sorted(median(rng.choices(deltas, k=len(deltas))) for _ in range(4000))
    return {"median": median(deltas), "bootstrap95": [draws[100], draws[3899]], "n": len(deltas)}


def summarise(rows):
    indexed = {(row["mode"], row["fault"], row["seed"]): row for row in rows}
    results = {}
    for mode in ("off", "signal", "vision"):
        clean = [row for row in rows if row["mode"] == mode and row["fault"] == "clean"]
        faults = [row for row in rows if row["mode"] == mode and row["fault"] != "clean"]
        results[mode] = {
            "empty_carries": proportion(sum(row["empty_carry"] for row in faults), len(faults)),
            "fault_intercepts": proportion(sum(row["intercepted"] for row in faults), len(faults)),
            "clean_placements": proportion(sum(row["outcome"] == "placed" for row in clean), len(clean)),
            "clean_step_delta_seconds": paired_timing([
                row["step_seconds"] - indexed["off", "clean", row["seed"]]["step_seconds"]
                for row in clean
            ]),
        }
    return results


@antioch.scenario(tags=["lrmate", "validation"], capture=False, config=CONFIG, kit_cache=KIT_CACHE)
def lrmate_grip_check(run: antioch.ScenarioRun, seed: int = 15501, seeds: int = 10) -> None:
    """Record clean controls, absent seals, and release at lift against v0."""
    if seeds < 1:
        raise ValueError("seeds must be positive")
    body = build("outputs/grip-check", speed=5.0, seed=seed)
    policy = from_json(Path("policies/v0.json").read_text())
    target = Target(-200.0, 600.0)
    park = (-200.0, 450.0, 150.0, CUP_OFF, 0.0)
    rows = []
    for case_seed in range(seed, seed + seeds):
        rng = random.Random(case_seed)
        x, y = rng.uniform(-215, -185), rng.uniform(285, 315)
        arms = [(fault, mode) for fault in ("clean", "seal", "lift") for mode in ("off", "signal", "vision")]
        rng.shuffle(arms)
        for fault, mode in arms:
            if body.move(*park) != "arrived":
                raise RuntimeError("could not reset to the benchmark start pose")
            body.rng.seed(case_seed)
            body.set_scene([("yellow_2x4_1", x, y, 0.0)])
            rows.append(measure(body, body.look()[0], target, policy, fault, mode, case_seed, "sim"))
    summary = summarise(rows)
    run.add_results({"trials": rows, "summary": summary})
    run.check("baseline carries empty on every injected fault", summary["off"]["empty_carries"]["count"] == 2 * seeds)
    run.check("v0 places every clean control", summary["off"]["clean_placements"]["count"] == seeds)
    for mode in ("signal", "vision"):
        intercepted = [row for row in rows if row["mode"] == mode and row["intercepted"]]
        run.check(f"{mode} retreats with the cup off after every intercept", all(row["retreat_arrived"] for row in intercepted))
        run.check(f"{mode} intercepts every injected fault", summary[mode]["fault_intercepts"]["count"] == 2 * seeds)
        run.check(f"{mode} preserves every clean placement", summary[mode]["clean_placements"]["count"] == seeds)
