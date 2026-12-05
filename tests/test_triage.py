import json
from types import SimpleNamespace

import pytest

from robot_loop.adapters import openai_llm
from robot_loop.domain import triage
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.policy import Policy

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
