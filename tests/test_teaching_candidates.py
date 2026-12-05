from argparse import Namespace

import pytest

from robot_loop.adapters import local
from robot_loop.adapters import teaching_candidates as store
from robot_loop.cmd import teach


def test_candidate_reload_preserves_exact_actions_and_global_version(tmp_path):
    root = tmp_path / "policies"
    args = Namespace(policies=root, task="sorting", base=None, episodes=8)
    revision = teach.train(args)
    record, values = store.load_candidate(root, args.task, revision)
    assert local.next_version(root) == 0
    assert record["generation"] == 1
    assert any(isinstance(state[-1], tuple) for state, _ in values)
    assert teach.train(args) == revision
    args.base = revision
    child = teach.train(args)
    child_record, child_values = store.load_candidate(root, args.task, child)
    assert child_values != values
    assert (
        child_record["generation"],
        child_record["parent"],
        child_record["training"]["start"],
    ) == (2, revision, 8)
    assert store.load_candidate(root, args.task, revision) == (record, values)
    with pytest.raises(FileNotFoundError):
        store.load_candidate(root, "reach", revision)
    path = store.candidate_dir(root, args.task) / f"{revision}.json"
    path.write_bytes(path.read_bytes() + b" ")
    with pytest.raises(ValueError, match="digest"):
        store.load_candidate(root, args.task, revision)


def test_holdout_has_paired_setups_and_independent_shift(monkeypatch, tmp_path):
    import json

    monkeypatch.setattr(teach, "HOLDOUT", range(50, 54))
    args = Namespace(
        policies=tmp_path, task="reach", base=None, episodes=4, runs=tmp_path / "runs"
    )
    args.candidate = teach.train(args)
    path = teach.evaluate(args)
    evidence = json.loads(path.read_bytes())
    assert evidence["candidate"] == args.candidate
    for name, gain in (("nominal", 1), ("shifted", 0.65)):
        trials = evidence["conditions"][name]["trials"]
        assert [r["seed"] for r in trials] == list(teach.HOLDOUT)
        for r in trials:
            assert r["candidate"]["setup"] == r["baseline"]["setup"]
            assert r["candidate"]["setup"]["gain"] == gain
    assert teach.evaluate(args) == path
    args.episodes = 51
    with pytest.raises(ValueError, match="holdout"):
        teach.train(args)
