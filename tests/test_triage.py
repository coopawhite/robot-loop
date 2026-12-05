import json
import subprocess
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from robot_loop.adapters import antioch, github, openai_llm
from robot_loop.cmd import triage as triage_cmd
from robot_loop.domain import suite, triage
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.policy import Policy, from_json, to_json

KINDS = ("khaki_tall_2x4", "yellow_2x4")
HEIGHTS = {"khaki_tall_2x4": 76.8, "yellow_2x4": 38.4}
TRUTH = {"khaki_tall_2x4_1": {"kind": "khaki_tall_2x4", "x": 0.0, "y": 0.0, "top": 76.8}}


def step(i, outcome, level=0, seen=(), version=1, dx=0.0):
    return Episode(
        id=f"e{i}", source="sim", policy_version=version, time=f"2026-12-05T0{i % 10}:00:00",
        block=Block("khaki", "khaki_tall_2x4", 5.0, 7.0, -90.0, 76.8), target=Target(100.0, 0.0, 0.0, 76.8 * level),
        correction=Correction(dx, 0.0), outcome=outcome, truth=TRUTH, seen=list(seen), task="stack", level=level,
    )


def test_numbers_give_pick_camera_landing_and_seat_errors():
    landed = {"kind": "khaki_tall_2x4", "x": 117.0, "y": 7.0, "top": 2 * 76.8 + 6.8}
    n = triage.numbers(step(1, "not_seated", level=1, seen=[landed], dx=-5.0), HEIGHTS)
    assert n.camera == (5.0, 7.0)
    assert n.pick == pytest.approx(7.0)
    assert n.landing == pytest.approx(12.0)
    assert n.seat == pytest.approx(6.8)


def test_clusters_count_each_attempt_once_and_group_failures_by_outcome():
    eps = [step(1, "placed"), step(2, "not_lifted"), step(2, "not_lifted"), step(3, "not_lifted"), step(4, "dropped")]
    found = triage.clusters(eps, HEIGHTS)
    assert [(c.outcome, c.failed, c.tried) for c in found] == [("not_lifted", 2, 4), ("dropped", 1, 4)]
    assert found[0].episode_ids == ("e2", "e3")


@pytest.mark.parametrize(
    ("k", "n", "lo", "hi", "text"),
    [
        (0, 10, 0.0, 0.2775, "0/10 (0%–28%)"),
        (5, 10, 0.2366, 0.7634, "5/10 (24%–76%)"),
        (10, 10, 0.7225, 1.0, "10/10 (72%–100%)"),
        (0, 0, 0.0, 1.0, "0/0 (0%–100%)"),
    ],
)
def test_wilson_interval(k, n, lo, hi, text):
    assert triage.wilson(k, n) == pytest.approx((lo, hi), abs=1e-4)
    assert triage.rate(k, n) == text


def test_newcombe_interval_excludes_zero_only_for_a_clear_gain():
    assert triage.newcombe(5, 30, 25, 30)[0] > 0
    assert triage.newcombe(10, 20, 13, 20)[0] < 0


def test_prompt_holds_the_clusters_and_no_secrets(monkeypatch):
    monkeypatch.setenv("OPENAI_API_KEY", "sk-test-secret")
    context = triage.Context(
        "policies/v9.json", json.dumps({"version": 9}), {"judge_placed_mm": 10.0}, {"yellow_2x4": 10.2},
        (7.67, 12.16), 1.5, "| v9 | ... |",
    )
    text = triage.prompt(triage.clusters([step(2, "not_lifted")], HEIGHTS), context)
    assert "sim v1 stack@0 khaki_tall_2x4 not_lifted" in text
    assert "sk-" not in text


def fix(**kw):
    return {"kind": "policy", "description": "d", "seat_mm": None, "hover_mm": None, "corrections": [], "diff": "",
            "expected": "e", **kw}


def proposal(*fixes, confidence=0.6):
    return json.dumps({"summary": "s", "hypotheses": [
        {"title": f"h{i}", "clusters": [], "root_cause": "r", "evidence": ["n"], "confidence": confidence - i / 10,
         "known_cause": "new", "issue": 104, "fix": f} for i, f in enumerate(fixes)
    ]})


CORRECTION = {"key": "yellow_2x4@1", "dx": -2.0, "dy": -3.0, "angle": 0.0, "press": 2.0}
DIFF = "--- a/robot_loop/domain/moves.py\n+++ b/robot_loop/domain/moves.py\n-DROP_CLEAR_MM = 1.0\n+DROP_CLEAR_MM = 0.5\n"


@pytest.mark.parametrize(
    ("text", "problem"),
    [
        ("not json", "not JSON"),
        (proposal(fix()), "changes nothing"),
        (proposal(fix(seat_mm=40.0)), "seat_mm"),
        (proposal(fix(corrections=[{**CORRECTION, "key": "red_2x2"}])), "unknown correction key"),
        (proposal(fix(corrections=[{**CORRECTION, "dx": 30.0}])), "dx 30.0 is past"),
        (proposal(fix(seat_mm=3.0), confidence=1.5), "confidence"),
        (proposal(fix(kind="code", diff=DIFF.replace("robot_loop/domain/moves.py", "calibration/robot.json"))), "outside"),
        (proposal(fix(kind="code")), "needs a diff"),
    ],
)
def test_validate_rejects_bad_proposals(text, problem):
    with pytest.raises(ValueError, match=problem):
        triage.validate(text, KINDS)


def test_the_top_testable_fix_is_the_most_confident_policy_fix():
    p = triage.validate(proposal(fix(kind="code", diff=DIFF), fix(corrections=[CORRECTION]), fix(seat_mm=2.0)), KINDS)
    top = triage.testable(p)
    assert top["title"] == "h1"
    new = triage.apply_fix(Policy(version=9, seat_mm=0.0), top["fix"], 10, "triage:gpt")
    assert new.version == 10 and new.place("yellow_2x4", 1) == Correction(-2.0, -3.0, 0.0, 2.0)
    assert new.trained_on == ("triage:gpt",)


def test_ab_is_better_only_beyond_the_noise():
    base = triage.arm("a", "v9", {"stack_runs": 10, "stack_rate": 0.1, "placed_by_level": {"stack@0": "10/10", "stack@1": "3/10", "unstack@0": "1/1"}})
    assert base.placed == (13, 20) and base.stacked == 1
    clear = triage.arm("b", "c", {"stack_runs": 10, "stack_rate": 0.3, "placed_by_level": {"stack@0": "10/10", "stack@1": "10/10", "stack@2": "9/10"}})
    close = triage.arm("c", "c", {"stack_runs": 10, "stack_rate": 0.1, "placed_by_level": {"stack@0": "10/10", "stack@1": "5/10"}})
    assert triage.better(base, clear) and not triage.better(base, close)
    assert "| Placed L2 | 0/0" in triage.ab_table(base, clear)


def test_best_model_is_the_newest_general_gpt():
    ids = ["gpt-5.5-pro", "gpt-6.2-sol-healthcare", "gpt-6.2-astra", "gpt-6.2-sol", "gpt-6.1-sol", "gpt-5.4-mini", "o3"]
    assert openai_llm.best_model(ids) == "gpt-6.2-sol"


def test_ask_sends_strict_json_schema_and_returns_the_text():
    calls = []
    llm = SimpleNamespace(responses=SimpleNamespace(create=lambda **kw: calls.append(kw) or SimpleNamespace(output_text="{}")))
    assert openai_llm.ask(llm, "gpt-6.2-sol", "inst", "data", triage.SCHEMA) == "{}"
    assert calls[0]["text"]["format"]["strict"] is True


@pytest.mark.parametrize(("pinned", "taken", "free"), [(10, {8, 9}, 10), (10, {9, 10}, 11), (10, {9, 10, 11}, 12), (0, set(), 0)])
def test_free_version_keeps_the_pinned_number_until_main_takes_it(pinned, taken, free):
    assert triage.free_version(pinned, taken) == free


@pytest.fixture
def triage_run(tmp_path, monkeypatch):
    """Runs triage on a logged proposal with Antioch and GitHub mocked; returns what they were sent."""
    monkeypatch.chdir(tmp_path)
    Path("policies").mkdir()
    Path("policies/v9.json").write_text(to_json(Policy(version=9)))
    sent = {"commands": [], "prs": [], "synced": []}
    main_has = {9}
    results = {
        "base": {"stack_runs": 10, "stack_rate": 0.1, "placed_by_level": {"stack@0": "10/10", "stack@1": "3/10"}},
        "change": {"stack_runs": 10, "stack_rate": 0.3,
                   "placed_by_level": {"stack@0": "10/10", "stack@1": "10/10", "stack@2": "9/10"}},
    }
    monkeypatch.setattr(antioch, "run", lambda c: sent["commands"].append(c) or ("base", "change")[len(sent["commands"]) % 2 - 1])
    monkeypatch.setattr(antioch, "results", results.get)
    monkeypatch.setattr(github, "main_versions", lambda folder: set(main_has))
    monkeypatch.setattr(github, "draft_pr", lambda *args: sent["prs"].append(args) or "https://pr")
    monkeypatch.setattr(triage_cmd, "sync_all", lambda ids: sent["synced"].extend(ids) or [])
    log = {"model": "gpt", "since": "2026-12-05", "base_policy": "policies/v9.json",
           "proposal": triage.validate(proposal(fix(corrections=[CORRECTION])), KINDS)}
    Path("runs/triage").mkdir(parents=True)
    Path("runs/triage/T.json").write_text(json.dumps(log))

    def run(*args):
        monkeypatch.setattr("sys.argv", ["triage", "--proposal", "runs/triage/T.json", *args])
        assert triage_cmd.main() == 0
        return sent

    run.main_has = main_has
    return run


def test_triage_publishes_both_arms(triage_run):
    assert triage_run("--antioch-session", "ses")["synced"] == ["base", "change"]


@pytest.mark.parametrize("seed", ["12", "21"])
def test_a_regression_seed_ab_never_runs_and_never_reaches_the_prompt(triage_run, seed):
    with pytest.raises(SystemExit):
        triage_run("--antioch-session", "ses", "--seed", seed)
    triage_run("--antioch-session", "ses", "--seed", "7")
    logged = json.loads(Path("runs/triage/T.json").read_text())
    assert (logged["ab"]["seed"], logged["ab"]["bank"]) == (7, "training")
    held = {**logged, "ab": {**logged["ab"], "seed": int(seed), "bank": "regression", "table": "| held-out counts |"}}
    legacy = {**logged, "ab": {**{k: v for k, v in logged["ab"].items() if k not in ("seed", "bank")},
                               "table": "| legacy counts |"}}
    Path("runs/triage/U.json").write_text(json.dumps(held))
    Path("runs/triage/V.json").write_text(json.dumps(legacy))
    past = triage_cmd.memory("runs/triage", Path("no-suite.md"), 9)
    assert [r["when"] for r in past["triage_rounds"]] == ["T"]
    assert "held-out counts" not in json.dumps(past) and "legacy counts" not in json.dumps(past)


@pytest.mark.parametrize(("provenance", "marker"), [({"seed": 12, "bank": "regression"}, "held-out counts"), ({}, "legacy counts")])
def test_replaying_a_logged_round_never_rewrites_its_ab_provenance(triage_run, provenance, marker):
    triage_run("--antioch-session", "ses")
    logged = json.loads(Path("runs/triage/T.json").read_text())
    ab = {k: v for k, v in logged["ab"].items() if k not in ("seed", "bank")} | provenance | {"table": f"| {marker} |"}
    Path("runs/triage/T.json").write_text(json.dumps({**logged, "ab": ab}))
    assert triage_cmd.memory("runs/triage", Path("no-suite.md"), 9)["triage_rounds"] == []
    triage_run()
    assert json.loads(Path("runs/triage/T.json").read_text())["ab"] == ab
    assert marker not in json.dumps(triage_cmd.memory("runs/triage", Path("no-suite.md"), 9))


def test_triage_sends_the_candidate_itself_not_its_unsynced_path(triage_run):
    sent = triage_run("--antioch-session", "ses")
    rows = [json.loads(c[c.index("--rows") + 1]) for c in sent["commands"]]
    assert all("--set" not in c for c in sent["commands"])
    assert rows[0] == {"task": "stack", "attempts": 10, "seed": 7, "explore_mm": 0, "policy": "policies/v9.json",
                       "origin": "triage"}
    candidate = from_json(rows[1]["policy"])
    assert candidate.version == 10 and candidate.place("yellow_2x4", 1) == Correction(-2.0, -3.0, 0.0, 2.0)


def test_triage_pins_the_version_at_the_proposal_and_takes_the_next_free_one_at_the_pr(triage_run):
    triage_run()
    assert json.loads(Path("runs/triage/T.json").read_text())["version"] == 10
    Path("policies/v10.json").write_text(to_json(Policy(version=10)))
    triage_run.main_has.update({10, 11})
    _branch, files, _message, title, body, _label = triage_run("--antioch-session", "ses")["prs"][0]
    assert from_json(files["policies/v12.json"]).version == 12
    assert title == "feat(learn): policy v12 from triage"
    assert "pinned v10, which main has taken since" in body
    assert json.loads(Path("runs/triage/T.json").read_text())["version"] == 10


def test_triage_publishes_the_pinned_version_while_main_leaves_it_free(triage_run):
    triage_run()
    Path("policies/v10.json").write_text(to_json(Policy(version=10)))
    _branch, files, _message, _title, body, _label = triage_run("--antioch-session", "ses")["prs"][0]
    assert from_json(files["policies/v10.json"]).version == 10
    assert "pinned" not in body


@pytest.mark.parametrize("passes", [True, False])
def test_with_the_gate_an_ab_winner_opens_a_pull_request_only_when_it_passes_the_suite(triage_run, monkeypatch, passes):
    comments = []
    monkeypatch.setattr(triage_cmd.suite_cmd, "gate", lambda base, candidate, session: passes)
    monkeypatch.setattr(github, "comment", lambda issue, body: comments.append(body) or "https://comment")
    sent = triage_run("--antioch-session", "ses", "--gate")
    assert (len(sent["prs"]), len(comments)) == ((1, 0) if passes else (0, 1))
    assert passes or "fails the regression suite gate" in comments[0]


def test_draft_pr_refuses_to_replace_a_policy_on_main(tmp_path, monkeypatch):
    def git(*args, cwd=tmp_path / "work"):
        subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True)

    git("init", "-q", "--bare", "-b", "main", str(tmp_path / "origin.git"), cwd=tmp_path)
    git("clone", "-q", str(tmp_path / "origin.git"), "work", cwd=tmp_path)
    (tmp_path / "work/policies").mkdir()
    (tmp_path / "work/policies/v10.json").write_text("{}")
    git("add", ".")
    git("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "v10")
    git("push", "-q", "origin", "HEAD:main")
    monkeypatch.chdir(tmp_path / "work")
    assert github.main_versions("policies") == {10}
    with pytest.raises(FileExistsError, match="policies/v10.json"):
        github.draft_pr("triage/x", {"policies/v10.json": "{}"}, "m", "t", "b", "l")


FOLLOWED = {"scenario_run_id": "a" * 32, "outcome": "passed", "params": {"seed": 7}, "results": {"stack_runs": 10}}


@pytest.mark.parametrize(("read", "expected"), [(antioch.record, FOLLOWED), (antioch.results, FOLLOWED["results"])])
def test_a_followed_run_is_read_from_its_record_not_the_summary_after_it(monkeypatch, read, expected):
    summary = {"type": "summary", "total": 1, "counts": {"passed": 1}, "outcome": "passed"}
    out = f"{json.dumps(FOLLOWED)}\n{json.dumps(summary)}\n"
    monkeypatch.setattr(subprocess, "run", lambda *a, **k: SimpleNamespace(stdout=out))
    assert read("a" * 32) == expected


def test_the_prompt_holds_earlier_rounds_and_suite_verdicts_but_no_regression_bank_data(tmp_path, monkeypatch):
    out = tmp_path / "triage"
    out.mkdir()
    past = {"model": "gpt", "since": "2026-12-04", "base_policy": "policies/v13.json", "version": 14,
            "proposal": json.loads(proposal(fix(corrections=[CORRECTION]))),
            "ab": {"better": False, "table": "| Placed, all levels | 9/30 | 10/30 |", "seed": 7, "bank": "training"}}
    (out / "2026-12-04T000000Z.json").write_text(json.dumps(past))
    (out / "checkpoint.json").write_text(json.dumps({"since": "2026-12-05"}))
    table = tmp_path / "suite.md"
    rows = [
        suite.Result(14, "7/look/fixed/nominal", "a" * 32, (3, 10), (10, 10)),
        suite.Result(14, "13/look/fixed/nominal", "b" * 32, (7, 13), (13, 13)),
        suite.Result(15, "7/look/fixed/nominal", "c" * 32, (1, 10), (10, 10)),
        suite.Result(15, "13/look/fixed/nominal", "d" * 32, (2, 13), (11, 13)),
    ]
    table.write_text(suite.HEADER + "\n" + "\n".join(map(suite.table_row, rows)) + "\n")
    held = replace(step(5, "dropped"), id="held-out-step", batch_id=suite.batch_id(13, "r", "seeded"))
    eps = [step(1, "placed"), step(2, "not_lifted"), held]
    monkeypatch.setattr(triage_cmd.wiring, "open_reader", lambda kind, root: SimpleNamespace(episodes=lambda since: eps))
    monkeypatch.setattr(openai_llm, "client", lambda: SimpleNamespace(models=SimpleNamespace(list=list)))
    monkeypatch.setattr(openai_llm, "ask", lambda *args: proposal(fix(corrections=[CORRECTION])))
    a = SimpleNamespace(since="2026-12-05", kind="local", root="", policy="policies/v14.json", policies="policies",
                        model="gpt", out=str(out), suite=table)
    text = triage_cmd.propose(a, "2026-12-05T010000Z", out / "checkpoint.json")["input"]
    data = json.loads(text[text.index("{"):text.rindex("}") + 1])
    assert data["history"]["triage_rounds"][0]["tested"] == "h0"
    assert data["history"]["triage_rounds"][0]["ab"]["better"] is False
    assert data["history"]["suite_verdicts"]["v15"] == {
        "7/look/fixed/nominal": "towers 1/10 (2%–40%) below 3/10 (11%–60%)", "13/look/fixed/nominal": "fail"}
    assert "held-out-step" not in text
    assert [c["cluster"] for c in data["clusters"]] == ["sim v1 stack@0 khaki_tall_2x4 not_lifted"]
    assert "/13" not in json.dumps(data["history"])
