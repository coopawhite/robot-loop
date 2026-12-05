"""Clusters new failures outside the regression bank, asks an OpenAI model for root causes and fixes with its earlier
rounds and the suite's verdicts, and with a session A/B tests the top policy fix in the sim.

uv run python -m robot_loop.cmd.triage [--since TIME] [--model NAME] [--antioch-session ID] [--proposal runs/triage/TIME.json]
"""

import argparse
import json
import shlex
from dataclasses import replace
from datetime import UTC, datetime
from pathlib import Path

from robot_loop.adapters import antioch, block_file, github, local, openai_llm
from robot_loop.cmd import suite as suite_cmd
from robot_loop.cmd import wiring
from robot_loop.cmd.sync_sim import sync_all
from robot_loop.domain import judge, moves, stack, suite, triage
from robot_loop.domain.policy import to_json

NOISE_MODEL = Path("vendor/lr_mate_starter/event_2026-12-05/cell/noise_model.json")
RESULTS = Path("docs/results.md")
SUITE = Path("docs/suite.md")
LABEL = "stream:learning"


def context(policy_path: Path, history: dict | None = None) -> triage.Context:
    kinds = block_file.load()
    noise = json.loads(NOISE_MODEL.read_text())
    bias = noise["servo"]["measured"]["marker_to_cup_bias"]["per_part_stale_corrected"].values()
    sizes = [part["magnitude_mm"] for part in bias]
    return triage.Context(
        policy_path=str(policy_path),
        policy_json=policy_path.read_text(),
        constants={
            "judge_placed_mm": judge.PLACED_MM,
            "judge_seated_mm": judge.SEATED_MM,
            "judge_moved_mm": judge.MOVED_MM,
            "grip_press_mm": moves.GRIP_PRESS_MM,
            "carry_clear_mm": moves.CARRY_CLEAR_MM,
            "stud_mm": moves.STUD_MM,
            "drop_clear_mm": moves.DROP_CLEAR_MM,
            "explore_mm_learning_batches": 10.0,
            "explore_mm_evaluations": 0.0,
        },
        cup_room_mm={stack.kind_of(k.name): k.cup_room for k in kinds.values()},
        camera_error_mm=(min(sizes), max(sizes)),
        look_noise_mm=noise["cube_find"]["randomise"]["per_camera_xy_mm_sigma"],
        evaluations=RESULTS.read_text(),
        history=history or {},
    )


def memory(folder: str, table: Path, incumbent: int) -> dict:
    """Earlier triage logs in folder and the suite's verdicts against the incumbent."""
    logs = {p.stem: json.loads(p.read_text()) for p in Path(folder).glob("*.json") if p.stem != "checkpoint"}
    results = suite.parse(table.read_text()) if table.exists() else []
    return triage.history(logs, suite.verdicts(results, incumbent), suite.TRAINING_SEEDS)


def propose(a, stamp: str, checkpoint: Path) -> dict | None:
    """Reads new attempts, asks the model and returns the log of its validated proposal, or None with nothing to triage."""
    since = a.since or (json.loads(checkpoint.read_text())["since"] if checkpoint.exists() else stamp[:10])
    eps = [ep for ep in wiring.open_reader(a.kind, a.root).episodes(since) if not suite.held_out(ep)]
    heights = {stack.kind_of(k.name): k.height for k in block_file.load().values()}
    found = triage.clusters(eps, heights)
    print(f"{len({ep.id for ep in eps})} attempts since {since}, {sum(c.failed for c in found)} failed, {len(found)} clusters")
    if not found:
        return None
    policy_path = Path(a.policy or local.latest_policy(a.policies))
    past = memory(a.out, a.suite, local.load_policy(policy_path).version)
    text = triage.prompt(found, context(policy_path, past))
    llm = openai_llm.client()
    model = a.model or openai_llm.best_model(m.id for m in llm.models.list())
    print(f"asking {model}")
    raw = openai_llm.ask(llm, model, triage.INSTRUCTIONS, text, triage.SCHEMA)
    log = {"model": model, "since": since, "base_policy": str(policy_path), "clusters": [c.name for c in found],
           "input": text, "raw": raw, "inputs": "training"}
    try:
        log["proposal"] = triage.validate(raw, tuple(heights))
    finally:
        write(a.out, stamp, log)
    checkpoint.write_text(json.dumps({"since": max(ep.time for ep in eps)}) + "\n")
    return log


def write(folder: str, stamp: str, log: dict) -> Path:
    path = Path(folder) / f"{stamp}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(log, indent=1) + "\n")
    return path


def ab(a, log: dict, top: dict, candidate: Path, version: int) -> None:
    """Runs both arms on the session, then opens a draft pull request or comments the negative result on #104."""
    sides = []
    for name, policy in ((log["base_policy"], log["base_policy"]), (str(candidate), candidate.read_text())):
        run_id = antioch.run(antioch.batch_command(a.antioch_session, policy, a.seed, a.attempts))
        print(f"{name}: run {run_id}")
        sides.append(triage.arm(run_id, name, antioch.results(run_id)))
    sync_all(s.run_id for s in sides)
    base, change = sides
    table = triage.ab_table(base, change)
    win = triage.better(base, change)
    log["ab"] = {"base": base.run_id, "change": change.run_id, "better": win, "table": table, "seed": a.seed,
                 "bank": "training"}
    print(table)
    head = f"Proposed by `{log['model']}` through `robot_loop.cmd.triage`, from failures since {log['since']}."
    ab_text = f"A/B on `lrmate_batch`, task stack, seed {a.seed}, {a.attempts} stack runs a side, explore 0:\n\n{table}"
    body = f"{head}\n\n{triage.hypothesis_text(top)}\n\n{ab_text}"
    verdict = "no gain beyond the noise"
    if win and a.gate:
        log["suite"] = win = suite_cmd.gate(Path(log["base_policy"]), candidate, a.antioch_session)
        body += "\n\nIt " + ("passes" if win else "fails") + " the regression suite gate in `docs/suite.md`."
        verdict = "it won the A/B but fails the regression suite gate"
    if win:
        final = triage.free_version(version, github.main_versions("policies"))
        text = candidate.read_text()
        if final != version:
            text = to_json(replace(local.load_policy(candidate), version=final))
            body += (f"\n\nThe proposal pinned v{version}, which main has taken since, so this publishes it as v{final}; "
                     f"the A/B ran the same policy numbered v{version}.")
        log["published_version"] = final
        path = f"policies/v{final}.json"
        message = f"Add policy v{final} from the triage loop: {top['title']}\n\n{head}"
        log["pr"] = github.draft_pr(
            f"triage/{Path(candidate).stem}", {path: text}, message,
            f"feat(learn): policy v{final} from triage", f"Refs #{top['issue']}\n\n{body}", LABEL,
        )
        print(f"opened {log['pr']}")
    else:
        log["comment"] = github.comment(104, f"**Triage A/B: {verdict}.**\n\n{body}")
        print(f"commented on #104: {log['comment']}")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="kind", choices=wiring.READERS, default="basin")
    ap.add_argument("--root", default="outputs/telemetry", help="folder for --from local, or of dated rows files for --from rows")
    ap.add_argument("--since", help="ISO 8601 time; by default the checkpoint, or today")
    ap.add_argument("--model", help="an OpenAI model; by default the newest one the key can use")
    ap.add_argument("--policies", default="policies")
    ap.add_argument("--policy", help="the base policy; by default the newest table policy")
    ap.add_argument("--out", default="runs/triage")
    ap.add_argument("--suite", type=Path, default=SUITE, help="the regression suite's table")
    ap.add_argument("--proposal", type=Path, help="a logged triage run to A/B test instead of asking again")
    ap.add_argument("--antioch-session", help="a warm session to run the A/B on; without it, stop after the proposal")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--attempts", type=int, default=10, choices=range(1, 11), metavar="1-10")
    ap.add_argument("--gate", action="store_true", help="open the pull request only when the winner passes the suite")
    a = ap.parse_args(argv)
    if a.seed in suite.REGRESSION_SEEDS:
        ap.error(f"seed {a.seed} is in the regression bank, which triage never runs on; pick one of {suite.TRAINING_SEEDS}")
    stamp = datetime.now(UTC).strftime("%Y-%m-%dT%H%M%SZ")
    if a.proposal:
        log, stamp = json.loads(a.proposal.read_text()), a.proposal.stem
    else:
        log = propose(a, stamp, Path(a.out) / "checkpoint.json")
        if log is None:
            print("no new failures")
            return 0
    for h in log["proposal"]["hypotheses"]:
        print(f"\n{triage.hypothesis_text(h)}\nRefs #{h['issue']}")
    top = triage.testable(log["proposal"])
    if top is None:
        print("\nno policy-level fix to A/B test")
        return 0
    candidate = Path(a.policies) / "candidates" / f"triage-{stamp}.json"
    if "version" not in log:
        log["version"] = local.load_policy(candidate).version if candidate.exists() else local.next_version(a.policies)
    if not candidate.exists():
        base = local.load_policy(log["base_policy"])
        new = triage.apply_fix(base, top["fix"], log["version"], f"triage:{log['model']}")
        candidate.parent.mkdir(parents=True, exist_ok=True)
        candidate.write_text(to_json(new))
    log["candidate"] = str(candidate)
    if not a.antioch_session:
        write(a.out, stamp, log)
        print(f"\nA/B for '{top['title']}': python -m robot_loop.cmd.triage --proposal {a.out}/{stamp}.json "
              f"--antioch-session SESSION_ID")
        for policy in (log["base_policy"], candidate.read_text()):
            print("  " + shlex.join(antioch.batch_command("SESSION_ID", policy, a.seed, a.attempts)))
        return 0
    try:
        ab(a, log, top, candidate, log["version"])
    finally:
        write(a.out, stamp, log)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
