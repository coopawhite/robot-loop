import json
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest

from robot_loop.adapters import antioch
from robot_loop.cmd import triage_loop as loop_cmd
from robot_loop.cmd import wiring
from robot_loop.domain import suite, triage_loop

SINCE = 1_000


def rec(run_id="r", scenario="lrmate_batch", outcome="passed", completed=2_000, **params):
    return {"scenario_run_id": run_id, "scenario": scenario, "outcome": outcome, "completed_at": completed,
            "params": {"task": "stack", "seed": 7, **params}}


@pytest.mark.parametrize(
    ("run", "why"),
    [
        (rec(), None),
        (rec(scenario="rl_stack_eval"), None),
        (rec(outcome="failed"), None),
        (rec(origin="triage"), "launched by triage"),
        (rec(origin="suite"), "launched by suite"),
        (rec(seed=12), "regression-bank seed 12"),
        (rec(seed=21), "regression-bank seed 21"),
        (rec(completed=SINCE - 1), triage_loop.BEFORE),
        (rec(outcome="errored"), "outcome errored"),
        (rec(scenario="rl_train"), "scenario rl_train"),
    ],
)
def test_only_finished_training_bank_runs_nobody_launched_from_triage_start_a_round(run, why):
    assert triage_loop.skip_reason(run, SINCE) == why


def test_the_runs_triage_and_the_suite_launch_never_start_a_round():
    command = antioch.batch_command("ses", "{}", 7, 10)
    rows = [json.loads(command[command.index("--rows") + 1])]
    rows += [suite.row(c, "{}", 10) for c in suite.cells()]
    assert [triage_loop.skip_reason(rec(**row), SINCE) for row in rows] == [
        "launched by triage", *["launched by suite"] * len(rows[1:])]


def test_runs_already_seen_are_not_new():
    assert triage_loop.new_runs([rec("a"), rec("b", seed=13)], {"a"}, SINCE) == {"b": "regression-bank seed 13"}


@pytest.mark.parametrize(
    ("keys", "pending", "go", "new"),
    [
        (["k1", "k2"], [], False, {"k2"}),
        (["k1", "k2"], ["k2"], True, {"k2"}),
        (["k1", "k2", "k3"], ["k2"], False, {"k2", "k3"}),
        (["k1"], [], False, set()),
    ],
)
def test_the_arms_bundles_start_a_round_once_none_arrived_since_the_last_look(keys, pending, go, new):
    assert triage_loop.settled(keys, ["k1"], pending) == (go, new)


@pytest.fixture
def loop(tmp_path, monkeypatch):
    """Runs the loop for a number of looks against faked Antioch, R2 and triage; returns what each was asked."""
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("OPENAI_API_KEY", "test")
    monkeypatch.setattr(wiring, "load_env", lambda: None)
    calls = {"synced": [], "triage": [], "sessions": [], "released": [], "runs": {"lrmate_batch": [], "rl_stack_eval": []}}
    keys = ["raw/robot/old/manifest.json"]
    monkeypatch.setattr(antioch, "finished", lambda s: list(calls["runs"][s]))
    monkeypatch.setattr(wiring, "r2", lambda: SimpleNamespace(keys=lambda prefix, name: list(keys)))
    monkeypatch.setattr(loop_cmd, "sync_all", lambda ids: calls["synced"].append(list(ids)) or [])
    monkeypatch.setattr(antioch, "new_session", lambda idle: calls["sessions"].append(idle) or f"ses-{len(calls['sessions'])}")
    monkeypatch.setattr(antioch, "alive", lambda s: True)
    monkeypatch.setattr(antioch, "sessions", list)
    monkeypatch.setattr(antioch, "release", calls["released"].append)

    def triage_main(argv):
        calls["triage"].append(argv)
        if "--proposal" not in argv:
            Path("runs/triage").mkdir(parents=True, exist_ok=True)
            Path(f"runs/triage/2026-12-05T0{len(calls['triage'])}0000Z.json").write_text(json.dumps({"candidate": "c"}))
        return 0

    monkeypatch.setattr(loop_cmd.triage_cmd, "main", triage_main)

    def run(*args, between=()):
        script = list(between)

        def sleep(s):
            if s == loop_cmd.SETTLE_S:
                return
            if not script:
                raise KeyboardInterrupt
            script.pop(0)()

        monkeypatch.setattr(loop_cmd, "sleep", sleep)
        monkeypatch.setattr("sys.argv", ["triage_loop", "--every", "5", "--since", "1970-01-01T00:00:00.001+00:00", *args])
        with pytest.raises(KeyboardInterrupt):
            loop_cmd.main()
        return calls

    run.calls, run.keys = calls, keys
    return run


def test_a_round_publishes_the_new_training_runs_together_and_reuses_one_session_until_exit(loop):
    runs = loop.calls["runs"]["lrmate_batch"]
    runs += [rec("a"), rec("b"), rec("ab", origin="triage"), rec("held", seed=15)]
    calls = loop(between=[lambda: runs.append(rec("c")), lambda: None])
    assert calls["synced"] == [["a", "b"], ["c"]]
    assert sum("--proposal" in argv for argv in calls["triage"]) == 2
    assert all("--gate" in argv for argv in calls["triage"] if "--proposal" in argv)
    assert calls["sessions"] == ["30m"]
    assert calls["released"] == ["ses-1"]


def test_a_dry_run_runs_nothing_and_keeps_no_checkpoint(loop):
    loop.calls["runs"]["lrmate_batch"].append(rec("a"))
    loop.keys.append("raw/robot/new/manifest.json")
    calls = loop("--dry-run", between=[lambda: None])
    assert (calls["synced"], calls["triage"], calls["sessions"]) == ([], [], [])
    assert not Path("runs/loop/checkpoint.json").exists()


def test_the_arms_new_bundles_start_one_round_once_they_settle(loop):
    calls = loop(between=[lambda: loop.keys.append("raw/robot/new/manifest.json"), lambda: None, lambda: None])
    assert calls["synced"] == []
    assert len([argv for argv in calls["triage"] if "--proposal" not in argv]) == 1


@pytest.mark.parametrize(
    ("listed", "ready"),
    [
        ([{"session_id": "ses-A", "state": "running", "access_phase": "ready"}], "ses-A"),
        ([{"session_id": "ses-A", "state": "running", "access_phase": "starting"},
          {"session_id": "ses-B", "state": "running", "access_phase": "ready"}], "ses-B"),
        ([{"session_id": "ses-A", "state": "stopping", "access_phase": "ready"}], None),
        ([], None),
    ],
)
def test_the_ready_session_is_a_running_one_that_takes_runs(listed, ready):
    assert triage_loop.ready_session(listed) == ready


def test_with_the_logins_sessions_full_the_ab_queues_on_its_ready_session_and_never_releases_it(loop, monkeypatch):
    def full(idle):
        raise subprocess.CalledProcessError(1, "antioch session new")

    monkeypatch.setattr(antioch, "new_session", full)
    monkeypatch.setattr(antioch, "sessions", lambda: [{"session_id": "ses-theirs", "state": "running",
                                                       "access_phase": "ready"}])
    loop.calls["runs"]["lrmate_batch"].append(rec("a"))
    calls = loop(between=[lambda: None])
    ab = [argv for argv in calls["triage"] if "--proposal" in argv]
    assert [argv[argv.index("--antioch-session") + 1] for argv in ab] == ["ses-theirs"]
    assert calls["released"] == []


def diagnoses(calls):
    return [argv for argv in calls["triage"] if "--proposal" not in argv]


@pytest.mark.parametrize("failure", ["raises", "returns"])
def test_a_failed_publish_is_retried_after_a_restart_and_nothing_is_diagnosed_without_its_data(loop, monkeypatch, failure):
    synced = []

    def sync_all(ids):
        synced.append(list(ids))
        if len(synced) == 1:
            if failure == "raises":
                raise RuntimeError("R2 down")
            return list(ids)
        return []

    monkeypatch.setattr(loop_cmd, "sync_all", sync_all)
    loop.calls["runs"]["lrmate_batch"].append(rec("a"))
    calls = loop()
    assert synced == [["a"]] and diagnoses(calls) == []
    loop()
    assert synced == [["a"], ["a"]] and len(diagnoses(calls)) == 1


def test_a_session_the_loop_started_is_released_when_its_first_ab_fails(loop, monkeypatch):
    def triage_main(argv):
        loop.calls["triage"].append(argv)
        if "--proposal" in argv:
            raise RuntimeError("A/B failed")
        Path("runs/triage").mkdir(parents=True, exist_ok=True)
        Path("runs/triage/2026-12-05T010000Z.json").write_text(json.dumps({"candidate": "c"}))
        return 0

    monkeypatch.setattr(loop_cmd.triage_cmd, "main", triage_main)
    loop.calls["runs"]["lrmate_batch"].append(rec("a"))
    assert loop()["released"] == ["ses-1"]


def test_an_ab_retry_is_skipped_once_its_log_holds_a_pull_request(loop, monkeypatch):
    def triage_main(argv):
        loop.calls["triage"].append(argv)
        log = Path("runs/triage/2026-12-05T010000Z.json")
        if "--proposal" in argv:
            log.write_text(json.dumps({"candidate": "c", "pr": "https://pr"}))
            raise RuntimeError("failed after opening the pull request")
        log.parent.mkdir(parents=True, exist_ok=True)
        log.write_text(json.dumps({"candidate": "c"}))
        return 0

    monkeypatch.setattr(loop_cmd.triage_cmd, "main", triage_main)
    loop.calls["runs"]["lrmate_batch"].append(rec("a"))
    calls = loop(between=[lambda: None, lambda: None])
    assert [len(diagnoses(calls)), len(calls["triage"])] == [1, 2]
    assert json.loads(Path("runs/loop/checkpoint.json").read_text())["proposal"] is None


@pytest.mark.parametrize(("arrival", "failures"), [("run", 1), ("robot", 2)])
def test_an_untested_proposal_is_retried_before_a_new_arrival_is_diagnosed(loop, monkeypatch, arrival, failures):
    tested = []

    def triage_main(argv):
        loop.calls["triage"].append(argv)
        if "--proposal" in argv:
            tested.append(Path(argv[argv.index("--proposal") + 1]).name)
            if len(tested) <= failures:
                raise RuntimeError("A/B failed")
            return 0
        Path("runs/triage").mkdir(parents=True, exist_ok=True)
        Path(f"runs/triage/2026-12-05T0{len(diagnoses(loop.calls))}0000Z.json").write_text(json.dumps({"candidate": "c"}))
        return 0

    def arrive():
        if arrival == "run":
            loop.calls["runs"]["lrmate_batch"].append(rec("b"))
        else:
            loop.keys.append("raw/robot/new/manifest.json")

    monkeypatch.setattr(loop_cmd.triage_cmd, "main", triage_main)
    loop.calls["runs"]["lrmate_batch"].append(rec("a"))
    loop(between=[arrive, lambda: None, lambda: None])
    first, second = "2026-12-05T010000Z.json", "2026-12-05T020000Z.json"
    assert tested == [first] * (failures + 1) + [second]


def test_a_proposal_whose_ab_fails_three_times_is_abandoned_once_and_the_loop_moves_on(loop, monkeypatch):
    tested, comments = [], []

    def triage_main(argv):
        loop.calls["triage"].append(argv)
        if "--proposal" in argv:
            tested.append(Path(argv[argv.index("--proposal") + 1]).name)
            if tested[-1] == "2026-12-05T010000Z.json":
                raise RuntimeError("session gone")
            return 0
        Path("runs/triage").mkdir(parents=True, exist_ok=True)
        Path(f"runs/triage/2026-12-05T0{len(diagnoses(loop.calls))}0000Z.json").write_text(json.dumps({"candidate": "c"}))
        return 0

    monkeypatch.setattr(loop_cmd.triage_cmd, "main", triage_main)
    monkeypatch.setattr(loop_cmd.github, "comment", lambda issue, body: comments.append((issue, body)))
    loop.calls["runs"]["lrmate_batch"].append(rec("a"))
    loop(between=[lambda: loop.calls["runs"]["lrmate_batch"].append(rec("b")), lambda: None, lambda: None])
    first = "2026-12-05T010000Z.json"
    assert tested == [first] * 3 + ["2026-12-05T020000Z.json"]
    assert comments == [(104, f"A/B for `runs/triage/{first}` failed 3 times: RuntimeError('session gone'); moving on")]
    assert json.loads(Path(f"runs/triage/{first}").read_text())["abandoned"] == "RuntimeError('session gone')"


def test_a_failed_abandonment_notice_is_retried_alone_after_a_restart(loop, monkeypatch):
    tested, comments = [], []

    def triage_main(argv):
        loop.calls["triage"].append(argv)
        if "--proposal" in argv:
            tested.append(argv)
            raise RuntimeError("session gone")
        Path("runs/triage").mkdir(parents=True, exist_ok=True)
        Path("runs/triage/2026-12-05T010000Z.json").write_text(json.dumps({"candidate": "c"}))
        return 0

    def comment(issue, body):
        comments.append(body)
        if len(comments) == 1:
            raise RuntimeError("GitHub down")
        return "https://comment"

    monkeypatch.setattr(loop_cmd.triage_cmd, "main", triage_main)
    monkeypatch.setattr(loop_cmd.github, "comment", comment)
    loop.calls["runs"]["lrmate_batch"].append(rec("a"))
    loop(between=[lambda: None, lambda: None])
    loop()
    log = json.loads(Path("runs/triage/2026-12-05T010000Z.json").read_text())
    assert (len(tested), len(comments)) == (3, 2)
    assert log["abandoned"] == "RuntimeError('session gone')" and log["abandon_notice"] == "https://comment"
    assert json.loads(Path("runs/loop/checkpoint.json").read_text())["proposal"] is None
