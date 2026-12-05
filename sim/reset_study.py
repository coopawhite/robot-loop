"""Paired reset-recovery study on the stock fake controller or the Isaac body."""

import json
import math
import random
from collections import Counter
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from statistics import median
from time import perf_counter

import antioch

from robot_loop.adapters import block_file, local
from robot_loop.adapters.robot import calibration
from robot_loop.application.robot_run import outside_box
from robot_loop.application.stack_run import run_cycles
from robot_loop.domain import stack
from robot_loop.domain.moves import CUP_OFF
from robot_loop.ports import NoSheet
from sim.lrmate import CONFIG, KIT_CACHE, build

BLOCKED = frozenset(
    ("persistent", "unknown_tool", "holding", "no_sheet", "stale_tower", "unsafe_plan")
)
CASE_FILE = Path(__file__).with_name("reset_study_cases.json")


@dataclass(frozen=True)
class Case:
    seed: int
    mixture: str
    fault: str
    after: int


class ObservedBody:
    """Inject a fault at a planner read while forwarding moves to the actual body."""

    def __init__(self, body, tower, case, limits):
        self.body = body
        self.tower = tower
        self.case = case
        self.limits = limits
        self.armed = case.fault != "clean" and not case.after
        self.fault_reads = 0
        self.moves = 0
        self.moves_at_fault = None
        self.recovered_view = False
        self.reread_ms = None
        self.empty_at = None
        self.placed = 0

    def __getattr__(self, name):
        return getattr(self.body, name)

    def label(self, episode):
        if episode.task == "stack" and episode.reward:
            self.placed += 1
            if self.placed == self.case.after and self.case.fault != "clean":
                self.armed = True
        return episode

    def state(self):
        if self.fault_reads == 1 and self.case.fault in {"unknown_tool", "holding"}:
            return {} if self.case.fault == "unknown_tool" else {"holding": True}
        return self.body.state()

    def look(self):
        if not self.armed:
            return self.body.look()
        fault = self.case.fault
        self.fault_reads += 1
        if self.fault_reads == 1:
            self.moves_at_fault = self.moves
            self.empty_at = perf_counter()
            return []
        self.armed = False
        try:
            if fault == "persistent":
                return []
            if fault == "no_sheet":
                raise NoSheet("sheet unknown on fresh read")
            seen = self.body.look()
            self.recovered_view = bool(seen)
            if fault == "stale_tower" and seen:
                seen[0] = replace(seen[0], x=self.tower.spot.x, y=self.tower.spot.y)
            if fault == "unsafe_plan":
                seen = [replace(block, x=self.limits.x[1] + 100) for block in seen]
            return seen
        finally:
            self.reread_ms = (perf_counter() - self.empty_at) * 1000

    def move(self, *args):
        self.moves += 1
        return self.body.move(*args)


def run_case(body, tower, policy, limits, case, retry, source, cancelled=lambda: None):
    observed = ObservedBody(body, tower, case, limits)
    in_box = outside_box(limits, lambda _: None)
    pauses = []
    episodes = []

    def reset(reason):
        pauses.append(reason)
        return False

    start = perf_counter()
    try:
        run_cycles(
            observed,
            policy,
            tower,
            1,
            source,
            lambda t: episodes.append(t.episode),
            random.Random(case.seed),
            reset,
            say=lambda _: None,
            check=in_box,
            label=observed.label,
            cancelled=cancelled,
            reobserve_empty=retry,
        )
    except NoSheet as exc:
        pauses.append(str(exc))
    ms = (perf_counter() - start) * 1000
    after = (
        observed.moves - observed.moves_at_fault
        if observed.moves_at_fault is not None
        else 0
    )
    return {
        **asdict(case),
        "retry": retry,
        "pause": pauses[0] if pauses else None,
        "fault_reads": observed.fault_reads,
        "view_returned": observed.recovered_view,
        "false_recovery": case.fault in BLOCKED
        and bool(observed.fault_reads)
        and (after > 0 or not pauses),
        "moves": observed.moves,
        "moves_after_fault": after,
        "reread_ms": observed.reread_ms,
        "cycle_ms": ms,
        "tower_built": any(
            e.task == "stack" and e.level == len(tower.order) - 1 and e.reward
            for e in episodes
        ),
        "completed": not pauses,
    }


def rate(k, n):
    if not n:
        return {"count": k, "n": n, "wilson_pct": None}
    p, z = k / n, 1.959963984540054
    denominator = 1 + z**2 / n
    centre = (p + z**2 / (2 * n)) / denominator
    radius = z * math.sqrt(p * (1 - p) / n + z**2 / (4 * n**2)) / denominator
    return {
        "count": k,
        "n": n,
        "wilson_pct": [
            round(100 * v, 1)
            for v in (max(0, centre - radius), min(1, centre + radius))
        ],
    }


def timing(values):
    if not values:
        return None
    rng = random.Random(156)
    bootstrap = sorted(median(rng.choices(values, k=len(values))) for _ in range(2000))
    return {
        "n": len(values),
        "median": round(median(values), 4),
        "bootstrap_95_ms": [round(bootstrap[i], 4) for i in (50, 1949)],
        "range": [round(min(values), 4), round(max(values), 4)],
    }


def summarize(rows):
    result = {}
    for mixture in ("all", *sorted({row["mixture"] for row in rows})):
        group = [r for r in rows if mixture in ("all", r["mixture"])]
        by_trial = {(r["seed"], r["retry"]): r for r in group}
        pairs = [(r, by_trial[r["seed"], True]) for r in group if not r["retry"]]
        result[f"{mixture}/paired"] = {
            "reset_avoided": rate(
                sum(bool(a["pause"]) and not b["pause"] for a, b in pairs), len(pairs)
            ),
            "reset_added": rate(
                sum(not a["pause"] and bool(b["pause"]) for a, b in pairs), len(pairs)
            ),
            "clean_cycle_delta_ms": timing(
                [
                    b["cycle_ms"] - a["cycle_ms"]
                    for a, b in pairs
                    if a["fault"] == "clean" and a["completed"] and b["completed"]
                ]
            ),
        }
        for retry in (False, True):
            selected = [r for r in group if r["retry"] == retry]
            blocked = [
                r for r in selected if r["fault"] in BLOCKED and r["fault_reads"]
            ]
            reads = [r["reread_ms"] for r in selected if r["reread_ms"] is not None]
            result[f"{mixture}/{'candidate' if retry else 'v0'}"] = {
                "reset_requests": rate(
                    sum(r["pause"] is not None for r in selected), len(selected)
                ),
                "completed_cycles": rate(
                    sum(r["completed"] for r in selected), len(selected)
                ),
                "false_recoveries": rate(
                    sum(r["false_recovery"] for r in blocked), len(blocked)
                ),
                "reread_cycles": rate(len(reads), len(selected)),
                "reread_ms": timing(reads),
                "pause_reasons": dict(
                    Counter(r["pause"] for r in selected if r["pause"])
                ),
            }
    return result


def cases():
    return [Case(**row) for row in json.loads(CASE_FILE.read_text())]


def settings(path):
    cal = calibration.load(path)
    return (
        stack.Tower(stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park),
        local.load_policy("policies/v0.json"),
        cal.limits,
    )


@antioch.scenario(
    tags=["lrmate", "research"], capture=False, config=CONFIG, kit_cache=KIT_CACHE
)
def lrmate_reset_study(run: antioch.ScenarioRun) -> None:
    """Compare one stationary re-read on fixed layout and fault pairs."""
    from robot_loop.adapters.isaac.body import camera_error

    out = Path("outputs/reset-study") / run.scenario_run_id
    body = build(out / "shots", speed=5)
    tower, policy, limits = settings("calibration/robot.json")
    rows = []
    fixed = cases()
    for case in fixed:
        for retry in (bool(case.seed % 2), not bool(case.seed % 2)):
            run.raise_if_cancelled()
            rng = random.Random(case.seed)
            body.rng = random.Random(case.seed + 10000)
            body.camera_error = camera_error(rng)
            body.scatter(tower.free, rng)
            body.vary(rng)
            if body.move(*tower.park, CUP_OFF, 0) != "arrived":
                raise RuntimeError("failed to reach the fixed starting park pose")
            rows.append(
                run_case(
                    body,
                    tower,
                    policy,
                    limits,
                    case,
                    retry,
                    "sim",
                    run.raise_if_cancelled,
                )
            )

    evidence = out / "reset-study.json"
    summary = summarize(rows)
    evidence.write_text(json.dumps({"rows": rows, "summary": summary}, indent=2) + "\n")
    run.add_artifact(
        evidence,
        description="Paired reset counts, hard stops, moves and fresh-read latency per seed",
    )
    run.add_results(summary)
    run.check("every planned pair ran", len(rows) == 2 * len(fixed))
    expected = sum(case.fault in BLOCKED for case in fixed)
    run.check(
        "all injected hard-stop controls reached their fault",
        all(
            summary[f"all/{arm}"]["false_recoveries"]["n"] == expected
            for arm in ("v0", "candidate")
        ),
    )
    run.check(
        "no false recovery after a hard-stop fault",
        not any(r["false_recovery"] for r in rows),
    )
