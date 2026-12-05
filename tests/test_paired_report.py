import json
from dataclasses import asdict, dataclass
from hashlib import sha256

import pytest

from robot_loop.adapters.paired_report import evaluate, read_evaluation
from robot_loop.application.paired import Trial, paired_trials
from robot_loop.cmd.paired_eval import load_stack_candidate
from robot_loop.domain.policy import Policy, to_json


@dataclass(frozen=True)
class Case:
    id: str
    candidate_first: bool = False


def measured(path, mismatch=False):
    plan = [Case(str(i), bool(i % 2)) for i in range(8)]

    def observe(case, arm):
        setup = asdict(Case("wrong")) if mismatch and case.id == "3" else asdict(case)
        return Trial(arm == "new", setup=setup)

    trials = paired_trials(plan, "old", "new", observe)
    evaluate(
        path,
        plan,
        (8,),
        trials,
        task="tool test",
        signal="endpoint/v1",
        source="synthetic",
        baseline="old",
        candidate="new",
    )
    return json.loads(path.read_text())


@pytest.mark.parametrize(
    "fault",
    [
        "setup",
        "manifest",
        "arm",
        "missing",
        "unexpected",
        "duplicate",
        "anchor",
        "verdict",
    ],
)
def test_replay_checks_provenance_and_requires_complete_pairs(tmp_path, fault):
    path = tmp_path / "evidence.json"
    data = measured(path, mismatch=fault == "setup")
    anchor = data["digest"]
    if fault == "manifest":
        data["manifest"]["signal"] = "changed"
    if fault == "arm":
        row = data["trials"][1]
        row["candidate"], row["baseline"] = row["baseline"], row["candidate"]
    if fault == "missing":
        del data["trials"][1]["candidate"]
    if fault == "unexpected":
        data["trials"][1]["layout"] = "development"
    if fault == "duplicate":
        data["trials"].append(data["trials"][0])
    if fault == "anchor":
        anchor = "wrong"
    if fault == "verdict":
        data["trials"][2]["candidate"]["completed"] = False
    path.write_text(json.dumps(data))
    gate, _, _ = read_evaluation(path, anchor)
    assert gate.decision == "abstain"
    assert not gate.looks


def test_truth_signal_does_not_require_robot_episode_fields(tmp_path):
    path = tmp_path / "evidence.json"
    data = measured(path)
    gate, rows, _ = read_evaluation(path, data["digest"])
    assert gate.decision == "promote"
    assert next(iter(rows[1])) == "layout"
    assert list(rows[1])[1:] == ["candidate", "baseline"]


def test_stack_candidate_keeps_version_and_artifact_identity(tmp_path):
    path = tmp_path / "v12.json"
    path.write_text(to_json(Policy(version=12)))
    policy, digest = load_stack_candidate(path)
    assert policy.version == 12
    assert digest == sha256(path.read_bytes()).hexdigest()


@pytest.mark.parametrize(
    "artifact", ["[]", '{"network": "model.pt", "corrections": {}}']
)
def test_stack_candidate_rejects_other_policy_formats(tmp_path, artifact):
    path = tmp_path / "candidate.json"
    path.write_text(artifact)
    with pytest.raises(ValueError, match="stack correction table"):
        load_stack_candidate(path)
