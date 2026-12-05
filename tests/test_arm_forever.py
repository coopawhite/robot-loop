import sys

import pytest

import robot_loop.adapters
from robot_loop.cmd import arm_forever

TABLE = '{"version": %d, "trained_on": [], "hover_mm": 50, "default": {}, "corrections": {}}'
NETWORK = '{"version": %d, "trained_on": [], "hover_mm": 50, "default": {}, "corrections": {}, "network": "v%d.pt"}'


@pytest.fixture
def policies(tmp_path, monkeypatch):
    monkeypatch.setattr(arm_forever, "LOG", tmp_path / "forever.log")
    folder = tmp_path / "policies"
    folder.mkdir()
    for v in (0, 2):
        (folder / f"v{v}.json").write_text(TABLE % v)
    for v in (1, 3):
        (folder / f"v{v}.json").write_text(NETWORK % (v, v))
    return folder


@pytest.mark.parametrize(
    ("last", "networks", "chosen"),
    [(None, True, "v2.json"), ("v0.json", True, "v3.json"), ("v1.json", True, "v2.json"), ("v2.json", False, "v2.json")],
)
def test_restarts_take_the_newest_table_and_network_policies_in_turn(policies, monkeypatch, last, networks, chosen):
    monkeypatch.setattr(arm_forever.local, "load_policy", lambda path: None)
    if not networks:
        for v in (1, 3):
            (policies / f"v{v}.json").unlink()
    assert arm_forever.next_policy(policies, last and policies / last).name == chosen


def torch_missing(monkeypatch):
    monkeypatch.setitem(sys.modules, "torch", None)
    monkeypatch.setitem(sys.modules, "robot_loop.adapters.net_policy", None)
    monkeypatch.delattr(robot_loop.adapters, "net_policy", raising=False)


def pt_file_missing(monkeypatch):
    def load(path):
        raise FileNotFoundError(f"No such file: {path.with_suffix('.pt')}")

    monkeypatch.setattr(arm_forever.local, "load_policy", load)


@pytest.mark.parametrize("broken", [torch_missing, pt_file_missing])
def test_a_network_that_wont_load_falls_back_to_the_table_policy_with_a_warning(policies, monkeypatch, capsys, broken):
    broken(monkeypatch)
    assert arm_forever.next_policy(policies, policies / "v2.json").name == "v2.json"
    assert "warning: " in capsys.readouterr().out


def test_the_last_policy_is_the_one_the_newest_restart_in_the_log_ran(tmp_path):
    log = tmp_path / "forever.log"
    assert arm_forever.last_policy(log) is None
    log.write_text(
        "2026-12-05T05:00:00Z restart at abc1234 with policies/v10.json (table policy) for 5 stack runs\n"
        "2026-12-05T05:10:38Z git fetch failed, running the current code: no network\n"
        "2026-12-05T06:00:00Z restart at abc1234 with policies/v8.json (network policy) for 5 stack runs\n"
        "2026-12-05T06:01:00Z runs/robot/STOP exists; arm_forever stops\n"
    )
    assert arm_forever.last_policy(log).as_posix() == "policies/v8.json"
