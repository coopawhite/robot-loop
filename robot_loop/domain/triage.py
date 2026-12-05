"""The triage loop's rules: failure clusters with their numbers, the model's prompt and answer, and the A/B verdict.

A model reads the clusters, proposes fixes as JSON, and a policy-level fix is tested in the sim against the policy it changes.
"""

import json
import math
import re
from collections import defaultdict
from dataclasses import dataclass, field, replace
from statistics import mean, median

from robot_loop.domain.model import Correction, Episode
from robot_loop.domain.policy import SHARED, Policy

ISSUES = {
    104: "Failure analysis: root causes of sim and real failures",
    151: "Recovery matched to the failure",
    152: "Honest nines: intervals and a promotion gate",
    153: "Near-miss margins",
    154: "Fault injection in sim",
    155: "Vacuum / grip check",
    156: "Fewer manual resets",
    157: "Network policy",
}
KNOWN_CAUSES = (
    ("not_lifted: the cup lip lands past the 10.2 mm cup room. In lrmate_batch the camera error is one hidden offset "
    "per seed, (5.32, 7.41) mm for seed 7, and exploration adds up to explore_mm on each axis (#104 cause 1)."),
    ("dropped: almost always the brick landed 10 to 20 mm from the target, past the judge's 10 mm, not a drop. The pick "
    "offset rides the wrist turn (bricks start at -90 degrees, the target is 0) into the place: landing is about "
    "camera error - R(turn) * pick offset (#104 cause 2)."),
    ("not_seated at level 1 and up: a landing error above the 4.75 mm the studs catch leaves the brick on the stud "
    "tips, 6.8 mm high (#104 cause 3, #33, #48, #55)."),
    ("Real arm: a cup offset of about 4.5 mm off the flange axis turns with wrist R and is not applied (#36); the place "
    "servo diverges on stale frames (#50); a Z readback 6.4 mm off and TOUCH timeouts stopped sessions."),
    "Data: a few sim not_lifted rows with a pick error under 10.2 mm have an empty `seen` and collapsed timestamps.",
    "Network v4's upper levels end not_seated because training seated the lower bricks at a fixed spot (#116).",
)
FIX_KINDS = ("policy", "code")
CODE_PATHS = ("robot_loop/domain/", "robot_loop/adapters/isaac/", "sim/")
MAX_DIFF_LINES = 60
LEVELS = 4
BOUNDS = {"dx": 20.0, "dy": 20.0, "angle": 10.0}
PRESS_MM = (0.0, 10.0)
SEAT_MM = (0.0, 15.0)
HOVER_MM = (20.0, 100.0)
SHOWN_IDS = 5


@dataclass(frozen=True)
class Numbers:
    """What one step's rows show, in mm; None where the row lacks the scene's truth or a landed brick."""

    pick: float | None = None  # the commanded cup lip from the true brick centre
    landing: float | None = None  # the landed brick from the target, less the camera error
    seat: float | None = None  # the landed brick's top above its seated height
    camera: tuple[float, float] | None = None  # where the cameras saw the picked brick, less where it was


@dataclass(frozen=True)
class Cluster:
    source: str
    policy_version: int
    task: str
    level: int
    kind: str
    outcome: str
    cause: str
    failed: int
    tried: int  # every step in the same source, version, task, level and kind
    episode_ids: tuple[str, ...]
    pick_mm: float | None
    landing_mm: float | None
    seat_mm: float | None
    camera_mm: tuple[float, float] | None

    @property
    def name(self) -> str:
        cause = f"/{self.cause}" if self.cause else ""
        return f"{self.source} v{self.policy_version} {self.task}@{self.level} {self.kind} {self.outcome}{cause}"


@dataclass(frozen=True)
class Context:
    """The rules and parameters the model may reason about and change."""

    policy_path: str
    policy_json: str
    constants: dict[str, float]
    cup_room_mm: dict[str, float]
    camera_error_mm: tuple[float, float]  # the size range lrmate_batch draws its hidden camera error from
    look_noise_mm: float
    evaluations: str  # the results table of past evaluations, as markdown
    history: dict = field(default_factory=dict)  # earlier triage rounds and the suite's verdicts, from history()


@dataclass(frozen=True)
class Arm:
    """One side of an A/B: stack runs built, and steps placed per level."""

    run_id: str
    policy: str
    stacked: int
    runs: int
    levels: dict[int, tuple[int, int]]

    @property
    def placed(self) -> tuple[int, int]:
        return sum(p for p, _ in self.levels.values()), sum(t for _, t in self.levels.values())


def numbers(ep: Episode, heights: dict[str, float]) -> Numbers:
    """The pick error, camera-corrected landing error, seat height and camera error of one step."""
    truth = [b for b in (ep.truth or {}).values() if isinstance(b, dict) and b.get("kind") == ep.block.kind]
    pick = camera = None
    if truth:
        true = min(truth, key=lambda b: math.dist((b["x"], b["y"]), (ep.block.x, ep.block.y)))
        camera = (ep.block.x - true["x"], ep.block.y - true["y"])
        pick = math.dist((ep.block.x + ep.correction.dx, ep.block.y + ep.correction.dy), (true["x"], true["y"]))
    landed = [b for b in ep.seen if b.get("kind") == ep.block.kind]
    if not landed or ep.outcome == "not_lifted":
        return Numbers(pick, None, None, camera)
    ex, ey = camera or (0.0, 0.0)
    b = min(landed, key=lambda b: math.dist((b["x"] - ex, b["y"] - ey), (ep.target.x, ep.target.y)))
    landing = math.dist((b["x"] - ex, b["y"] - ey), (ep.target.x, ep.target.y))
    height = heights.get(ep.block.kind)
    seat = b["top"] - (ep.target.surface + height) if height is not None else None
    return Numbers(pick, landing, seat, camera)


def _median(values) -> float | None:
    values = [v for v in values if v is not None]
    return round(median(values), 1) if values else None


def clusters(episodes: list[Episode], heights: dict[str, float]) -> list[Cluster]:
    """The failed steps grouped by source, version, task, level, kind, outcome and cause, largest first."""
    tried: dict[tuple, int] = defaultdict(int)
    failed: dict[tuple, list[Episode]] = defaultdict(list)
    for ep in {ep.id: ep for ep in episodes}.values():
        group = (ep.source, ep.policy_version, ep.task, ep.level, ep.block.kind)
        tried[group] += 1
        if not ep.reward:
            failed[(*group, ep.outcome, ep.cause)].append(ep)
    out = []
    for key, eps in failed.items():
        nums = [numbers(ep, heights) for ep in eps]
        cams = [n.camera for n in nums if n.camera]
        out.append(
            Cluster(
                *key,
                failed=len(eps),
                tried=tried[key[:5]],
                episode_ids=tuple(sorted(ep.id for ep in eps)[:SHOWN_IDS]),
                pick_mm=_median(n.pick for n in nums),
                landing_mm=_median(n.landing for n in nums),
                seat_mm=_median(n.seat for n in nums),
                camera_mm=(round(mean(c[0] for c in cams), 1), round(mean(c[1] for c in cams), 1)) if cams else None,
            )
        )
    return sorted(out, key=lambda c: (-c.failed, c.name))


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    """The Wilson score 95% interval of k successes in n."""
    if n == 0:
        return 0.0, 1.0
    p = k / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return max(0.0, centre - half), min(1.0, centre + half)


def newcombe(k1: int, n1: int, k2: int, n2: int) -> tuple[float, float]:
    """Newcombe's 95% interval for the second rate minus the first, from their Wilson intervals."""
    p1, p2 = k1 / n1 if n1 else 0.0, k2 / n2 if n2 else 0.0
    (l1, u1), (l2, u2) = wilson(k1, n1), wilson(k2, n2)
    d = p2 - p1
    return d - math.sqrt((p2 - l2) ** 2 + (u1 - p1) ** 2), d + math.sqrt((u2 - p2) ** 2 + (p1 - l1) ** 2)


def _num(nullable: bool = False) -> dict:
    return {"type": ["number", "null"] if nullable else "number"}


SCHEMA = {
    "type": "object",
    "additionalProperties": False,
    "required": ["summary", "hypotheses"],
    "properties": {
        "summary": {"type": "string"},
        "hypotheses": {
            "type": "array",
            "items": {
                "type": "object",
                "additionalProperties": False,
                "required": ["title", "clusters", "root_cause", "evidence", "confidence", "known_cause", "issue", "fix"],
                "properties": {
                    "title": {"type": "string"},
                    "clusters": {"type": "array", "items": {"type": "string"}},
                    "root_cause": {"type": "string"},
                    "evidence": {"type": "array", "items": {"type": "string"}},
                    "confidence": _num(),
                    "known_cause": {"type": "string"},
                    "issue": {"type": "integer", "enum": sorted(ISSUES)},
                    "fix": {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind", "description", "seat_mm", "hover_mm", "corrections", "diff", "expected"],
                        "properties": {
                            "kind": {"type": "string", "enum": list(FIX_KINDS)},
                            "description": {"type": "string"},
                            "seat_mm": _num(nullable=True),
                            "hover_mm": _num(nullable=True),
                            "corrections": {
                                "type": "array",
                                "items": {
                                    "type": "object",
                                    "additionalProperties": False,
                                    "required": ["key", "dx", "dy", "angle", "press"],
                                    "properties": {
                                        "key": {"type": "string"},
                                        **{k: _num() for k in ("dx", "dy", "angle", "press")},
                                    },
                                },
                            },
                            "diff": {"type": "string"},
                            "expected": {"type": "string"},
                        },
                    },
                },
            },
        },
    },
}

INSTRUCTIONS = """You are the failure-triage engineer for a FANUC LR Mate 200iC/5L that stacks four LEGO-like bricks with a \
suction cup, on the real arm and in an Isaac Sim twin on Antioch. You get failure clusters with numbers, the known causes, \
and the rules and parameters the code runs on. Find the root causes of the biggest failure clusters and propose fixes.

Rules:
- Do not rediscover a known cause unless the numbers show something new about it (a new size, a new level, a policy \
version it now dominates). Say which known cause a hypothesis extends, or "new".
- Every hypothesis cites numbers from the clusters as evidence: counts, rates, pick, landing, seat and camera errors.
- A fix is concrete and testable. Prefer kind "policy": set seat_mm or hover_mm, or replace whole corrections in the \
policy file. A correction key is a block kind (a pick correction) or kind@level (the place correction for that level); \
press is the place's push below the seated height. Corrections replace the named entry; leave others alone.
- Kind "code" is a small unified diff (git diff format, paths a/... b/...) that changes only sim or domain parameters \
under robot_loop/domain/, robot_loop/adapters/isaac/ or sim/, at most 60 changed lines. Leave seat_mm and hover_mm \
null and corrections empty for a code fix; leave diff empty for a policy fix.
- A policy fix is A/B tested on lrmate_batch, task stack, explore_mm 0, the same seed against the base policy, with at \
most 10 stack runs per side. Propose a change big enough to show in that test.
- confidence is your probability, 0 to 1, that the fix raises the placed-step rate. issue is the most relevant issue.
- history holds the earlier triage rounds, oldest first, with each tested fix's A/B, and the regression suite's \
verdict per cell for each version. Do not propose again a fix whose A/B showed no gain unless you say what is different; \
build on fixes that won or partly worked. A suite cell that fails is a regression to explain.
- Order hypotheses by expected gain, at most 5."""


def _cluster_line(c: Cluster) -> dict:
    return {
        "cluster": c.name,
        "failed": c.failed,
        "tried": c.tried,
        "median_pick_error_mm": c.pick_mm,
        "median_landing_error_mm": c.landing_mm,
        "median_seat_height_mm": c.seat_mm,
        "mean_camera_error_mm": c.camera_mm,
        "episode_ids": list(c.episode_ids),
    }


def prompt(found: list[Cluster], context: Context, limit: int = 30) -> str:
    """The model's input: clusters, known causes, the rules, the policy and the past evaluations. It holds no secrets."""
    data = {
        "clusters": [_cluster_line(c) for c in found[:limit]],
        "known_causes": list(KNOWN_CAUSES),
        "issues": {str(k): v for k, v in ISSUES.items()},
        "parameters": {
            **context.constants,
            "cup_room_mm": context.cup_room_mm,
            "sim_camera_error_size_mm": list(context.camera_error_mm),
            "sim_look_noise_sigma_mm": context.look_noise_mm,
        },
        "base_policy_path": context.policy_path,
        "base_policy": json.loads(context.policy_json),
        "history": context.history,
    }
    return (
        "Field notes: pick error is the commanded cup lip from the true brick centre. Landing error is the landed brick "
        "from the target with the camera error taken off. Seat height is the landed top above its seated height. "
        "Camera error is where the cameras saw the picked brick less where it was. Real-arm rows have no truth, so "
        "those are null.\n\n" + json.dumps(data, indent=1) + "\n\nPast evaluations:\n" + context.evaluations
    )


def history(logs: dict[str, dict], suite: dict[str, dict[str, str]], training: tuple[int, ...]) -> dict:
    """Earlier triage rounds by their stamp, oldest first: hypotheses, the fix tested and its A/B and pull request, and
    the suite's verdict per cell for each version. A round shows only if its own A/B says it ran on a training seed, or,
    with no A/B, its log says its clusters left the regression bank out."""
    rounds = []
    for stamp, log in sorted(logs.items()):
        ab = log.get("ab")
        trusted = ab.get("seed") in training and ab.get("bank") == "training" if ab else log.get("inputs") == "training"
        if "proposal" not in log or not trusted:
            continue
        top = testable(log["proposal"])
        rounds.append({
            "when": stamp,
            "base_policy": log["base_policy"],
            "hypotheses": [
                {"title": h["title"], "root_cause": h["root_cause"], "confidence": h["confidence"],
                 "fix": h["fix"]["description"]}
                for h in log["proposal"]["hypotheses"]
            ],
            "tested": top["title"] if top else None,
            "candidate_version": log.get("version"),
            "ab": {"better": ab["better"], "table": ab["table"]} if ab else "not run",
            "published_version": log.get("published_version"),
        })
    return {"triage_rounds": rounds, "suite_verdicts": suite}


def _check_correction(c: dict, kinds: tuple[str, ...]) -> list[str]:
    kind, _, level = c["key"].partition("@")
    problems = []
    if kind not in (*kinds, SHARED) or (level and not (level.isdigit() and int(level) < LEVELS)):
        problems.append(f"unknown correction key {c['key']!r}")
    problems += [f"{c['key']} {k} {c[k]} is past {b}" for k, b in BOUNDS.items() if abs(c[k]) > b]
    if not PRESS_MM[0] <= c["press"] <= PRESS_MM[1]:
        problems.append(f"{c['key']} press {c['press']} is outside {PRESS_MM}")
    return problems


def _diff_paths(diff: str) -> list[str]:
    return re.findall(r"^\+\+\+ b/(\S+)", diff, flags=re.MULTILINE)


def _check_fix(fix: dict, kinds: tuple[str, ...]) -> list[str]:
    if fix["kind"] == "code":
        paths = _diff_paths(fix["diff"])
        changed = [
            line for line in fix["diff"].splitlines()
            if line[:1] in "+-" and not line.startswith(("+++", "---"))
        ]
        problems = [] if paths else ["a code fix needs a diff"]
        problems += [f"{p} is outside {CODE_PATHS}" for p in paths if not p.startswith(CODE_PATHS)]
        return problems + ([f"the diff changes {len(changed)} lines"] if len(changed) > MAX_DIFF_LINES else [])
    problems = [p for c in fix["corrections"] for p in _check_correction(c, kinds)]
    for name, (lo, hi) in (("seat_mm", SEAT_MM), ("hover_mm", HOVER_MM)):
        if fix[name] is not None and not lo <= fix[name] <= hi:
            problems.append(f"{name} {fix[name]} is outside {(lo, hi)}")
    if fix["seat_mm"] is None and fix["hover_mm"] is None and not fix["corrections"]:
        problems.append("a policy fix changes nothing")
    return problems


def validate(text: str, kinds: tuple[str, ...]) -> dict:
    """The model's answer as a proposal, or ValueError naming every problem with it."""
    try:
        proposal = json.loads(text)
    except json.JSONDecodeError as e:
        raise ValueError(f"not JSON: {e}") from None
    hypotheses = proposal.get("hypotheses") if isinstance(proposal, dict) else None
    problems = [] if isinstance(hypotheses, list) and hypotheses else ["no hypotheses"]
    if problems:
        raise ValueError(problems[0])
    for i, h in enumerate(proposal["hypotheses"]):
        missing = [k for k in SCHEMA["properties"]["hypotheses"]["items"]["required"] if k not in h]
        if missing or not isinstance(h.get("fix"), dict) or h["fix"].get("kind") not in FIX_KINDS:
            problems.append(f"hypothesis {i}: missing {missing or 'a valid fix'}")
            continue
        if not 0.0 <= h["confidence"] <= 1.0:
            problems.append(f"hypothesis {i}: confidence {h['confidence']} is outside 0 to 1")
        if h["issue"] not in ISSUES:
            problems.append(f"hypothesis {i}: issue #{h['issue']} is not one of {sorted(ISSUES)}")
        if not h["evidence"]:
            problems.append(f"hypothesis {i}: no evidence")
        problems += [f"hypothesis {i}: {p}" for p in _check_fix(h["fix"], kinds)]
    if problems:
        raise ValueError("; ".join(problems))
    return proposal


def testable(proposal: dict) -> dict | None:
    """The most confident hypothesis whose fix is a policy change, which the A/B can test."""
    ranked = sorted(proposal["hypotheses"], key=lambda h: -h["confidence"])
    return next((h for h in ranked if h["fix"]["kind"] == "policy"), None)


def apply_fix(policy: Policy, fix: dict, version: int, trained_on: str) -> Policy:
    """The base policy with the fix's seat, hover and corrections, as a new version."""
    corrections = dict(policy.corrections)
    for c in fix["corrections"]:
        corrections[c["key"]] = Correction(c["dx"], c["dy"], c["angle"], c["press"])
    return replace(
        policy,
        version=version,
        corrections=corrections,
        seat_mm=policy.seat_mm if fix["seat_mm"] is None else fix["seat_mm"],
        hover_mm=policy.hover_mm if fix["hover_mm"] is None else fix["hover_mm"],
        trained_on=(*policy.trained_on, trained_on),
    )


def free_version(pinned: int, taken) -> int:
    """The pinned version while it is past every version taken, else the next free one."""
    top = max(taken, default=-1)
    return pinned if pinned > top else top + 1


def arm(run_id: str, policy: str, results: dict) -> Arm:
    """One A/B side from an lrmate_batch run's results."""
    levels = {}
    for key, value in results.get("placed_by_level", {}).items():
        task, _, level = key.partition("@")
        if task == "stack":
            placed, tried = value.split("/")
            levels[int(level)] = (int(placed), int(tried))
    runs = int(results.get("stack_runs", 0))
    return Arm(run_id, policy, round(results.get("stack_rate", 0.0) * runs), runs, dict(sorted(levels.items())))


def better(base: Arm, change: Arm) -> bool:
    """The change places more steps beyond the run-to-run noise, and builds no fewer towers."""
    lo, _ = newcombe(*base.placed, *change.placed)
    return lo > 0 and change.stacked / max(1, change.runs) >= base.stacked / max(1, base.runs)


def rate(k: int, n: int) -> str:
    """k/n with its Wilson 95% interval."""
    lo, hi = wilson(k, n)
    return f"{k}/{n} ({lo:.0%}–{hi:.0%})"


def ab_table(base: Arm, change: Arm) -> str:
    """The A/B as markdown: stack rate and placed by level, each with its Wilson 95% interval and n."""
    levels = sorted(set(base.levels) | set(change.levels))
    rows = [
        "| | Base | Change |",
        "|---|---|---|",
        f"| Run | `{base.run_id}` | `{change.run_id}` |",
        f"| Policy | `{base.policy}` | `{change.policy}` |",
        f"| Stack rate | {rate(base.stacked, base.runs)} | {rate(change.stacked, change.runs)} |",
        *(
            f"| Placed L{lvl} | {rate(*base.levels.get(lvl, (0, 0)))} | {rate(*change.levels.get(lvl, (0, 0)))} |"
            for lvl in levels
        ),
        f"| Placed, all levels | {rate(*base.placed)} | {rate(*change.placed)} |",
    ]
    lo, hi = newcombe(*base.placed, *change.placed)
    return "\n".join(rows) + f"\n\nChange minus base, placed steps: {lo:+.0%} to {hi:+.0%} (Newcombe 95%)."


def hypothesis_text(h: dict) -> str:
    """One hypothesis as markdown, for a pull request or a comment."""
    fix = h["fix"]
    lines = [
        f"**{h['title']}** (confidence {h['confidence']:.2f}, extends: {h['known_cause']})",
        "",
        h["root_cause"],
        "",
        "Evidence:",
        *(f"- {e}" for e in h["evidence"]),
        "",
        f"Fix ({fix['kind']}): {fix['description']}",
        f"Expected: {fix['expected']}",
    ]
    return "\n".join(lines)
