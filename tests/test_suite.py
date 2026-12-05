import json
from dataclasses import replace

import pytest

from robot_loop.adapters import antioch, local
from robot_loop.adapters.bundles import BundleReader
from robot_loop.adapters.local import Folder
from robot_loop.application.publish import publish_telemetry
from robot_loop.cmd import suite as suite_cmd
from robot_loop.cmd import train as train_cmd
from robot_loop.domain import suite
from robot_loop.domain.bundle import Telemetry
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.policy import Policy, to_json

CUBE = Block("red", "cube", -200.0, 300.0, 0.0, 60.0)


@pytest.mark.parametrize(
    ("candidate", "incumbent", "verdict"),
    [
        (((3, 10), (10, 10)), ((3, 10), (10, 10)), "pass"),
        (((6, 10), (10, 10)), ((3, 10), (9, 10)), "pass"),
        (((1, 10), (10, 10)), ((3, 10), (10, 10)), "towers 1/10 (2%–40%) below 3/10 (11%–60%)"),
        (((3, 10), (9, 10)), ((3, 10), (10, 10)), "level 0 9/10 (60%–98%) below 10/10 (72%–100%)"),
        (None, ((3, 10), (10, 10)), "not run"),
    ],
)
def test_a_cell_passes_when_neither_lower_bound_falls_below_the_incumbents(candidate, incumbent, verdict):
    verdicts = suite.gate({"7/look/fixed/nominal": candidate} if candidate else {}, {"7/look/fixed/nominal": incumbent})
    assert verdicts == {"7/look/fixed/nominal": verdict}
    assert suite.promote(verdicts) == (verdict == "pass")


@pytest.mark.parametrize(
    ("candidate", "incumbent", "verdict"),
    [
        (((0, 0), (0, 0)), ((0, 10), (0, 30)), "not run"),
        (((1, 10), (5, 10)), ((0, 0), (0, 0)), suite.INCOMPLETE),
        (((1, 10), (5, 10)), None, suite.INCOMPLETE),
    ],
)
def test_a_cell_with_no_trials_on_either_side_never_passes(candidate, incumbent, verdict):
    cell = suite.cells()[0]
    verdicts = suite.gate({cell.name: candidate}, {cell.name: incumbent} if incumbent else {}, [cell])
    assert verdicts == {cell.name: verdict} and not suite.promote(verdicts)


def test_replaying_the_same_seeded_cell_does_not_turn_a_failed_gate_into_a_pass():
    cell = suite.cells()[0].name
    results = [suite.Result(16, cell, "i" * 32, (10, 10), (10, 10))]
    results += [suite.Result(17, cell, f"{i:032x}", (9, 10), (9, 10)) for i in range(10)]
    assert not suite.promote(suite.gate(suite.pooled(results, 17), suite.pooled(results, 16)))


def test_no_incumbent_results_promote_nothing():
    assert not suite.promote(suite.gate({"7/look/fixed/nominal": ((1, 1), (1, 1))}, {}))


def test_the_table_reads_back_and_the_gate_takes_each_cells_newest_run():
    rows = [
        suite.Result(14, "7/look/fixed/nominal", "a" * 32, (2, 5), (5, 5)),
        suite.Result(14, "7/look/fixed/nominal", "b" * 32, (1, 5), (4, 6)),
        suite.Result(15, "7/look/fixed/nominal", "c" * 32, (5, 5), (5, 5)),
    ]
    text = suite.HEADER + "\n" + "\n".join(suite.table_row(r) for r in [*rows, rows[0]])
    assert suite.parse(text) == [*rows, rows[0]]
    assert suite.pooled(suite.parse(text), 14) == {"7/look/fixed/nominal": ((2, 5), (5, 5))}


@pytest.mark.parametrize(
    ("seed", "camera", "batch", "held"),
    [(7, "seeded", "sim-r", False), (7, "real", "sim-real-r", False), (12, "seeded", "regression-sim-r", True),
     (21, "real", "regression-sim-real-r", True), (11, "seeded", "sim-r", False)],
)
def test_only_regression_bank_batches_are_held_out(seed, camera, batch, held):
    assert suite.batch_id(seed, "r", camera) == batch
    assert suite.held_out(replace(episode("e"), batch_id=batch)) is held


def test_a_cell_round_trips_through_its_lrmate_batch_row():
    for cell in suite.cells():
        assert suite.cell_from_params(suite.row(cell, "{}", 5)) == cell
        assert suite.cell_of(cell.name) == cell
    assert {c.regression for c in suite.cells()} == {False, True}
    assert {c.layout for c in suite.cells()} == {"jittered"}
    assert suite.cell_from_params({"seed": 7, "camera": "real"}).layout == "fixed"


def episode(id, batch_id="", dx=0.0):
    return Episode(id, "sim", 0, "2026-12-05T00:00:00+00:00", CUBE, Target(-200.0, 600.0), Correction(dx, 0.0), "placed",
                   batch_id=batch_id)


def test_regression_bank_attempts_stay_queryable_but_never_train(tmp_path, monkeypatch):
    root = tmp_path / "telemetry"
    held = [episode(f"h{i}", suite.batch_id(13, "r1", "seeded"), dx=9.0) for i in range(3)]
    trained = [episode(f"t{i}", suite.batch_id(7, "r2", "seeded"), dx=1.0) for i in range(3)]
    for ep in [*held, *trained]:
        publish_telemetry(Folder(root), Telemetry(ep))
    assert {ep.id for ep in BundleReader(Folder(root)).episodes()} == {"h0", "h1", "h2", "t0", "t1", "t2"}
    policies = tmp_path / "policies"
    local.save_policy(policies, Policy(0))
    monkeypatch.setattr("sys.argv", ["train", "--from", "local", "--root", str(root), "--policies", str(policies)])
    train_cmd.main()
    new = local.load_policy(policies / "v1.json")
    assert new.trained_on == ("local:sim=3",)
    assert new.correction(CUBE).dx == pytest.approx(1.0)


def test_suite_runs_one_row_per_cell_appends_the_table_and_gates(tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)
    (tmp_path / "policies").mkdir()
    (tmp_path / "policies/v14.json").write_text(to_json(Policy(14)))
    (tmp_path / "v15.json").write_text(to_json(Policy(15)))
    table = tmp_path / "suite.md"
    sent = []
    cells = suite.cells((7, 12))
    ids = [f"{i:032x}" for i in range(len(cells))]
    results = {"stack_runs": 5, "stack_rate": 0.4, "placed_by_level": {"stack@0": "5/5"}}
    monkeypatch.setattr(antioch, "run_all", lambda c: sent.append(c) or ids)
    synced = []
    monkeypatch.setattr(suite_cmd, "sync_all", lambda run_ids: synced.extend(run_ids) or [])
    monkeypatch.setattr(antioch, "record", lambda run_id: {
        "params": suite.row(cells[ids.index(run_id)], "{}", 5), "results": results, "outcome": "passed"})
    for policy in ("policies/v14.json", "v15.json"):
        monkeypatch.setattr("sys.argv", ["suite", policy, "--antioch-session", "ses", "--seeds", "7,12", "--n", "5",
                                         "--table", str(table)])
        assert suite_cmd.main() == 0
    rows = json.loads(sent[1][sent[1].index("--rows") + 1])
    assert [suite.cell_from_params(r) for r in rows] == cells
    assert all(r["policy"] == to_json(Policy(15)) and r["attempts"] == 5 for r in rows)
    assert [r.version for r in suite.parse(table.read_text())] == [14] * 4 + [15] * 4
    out = capsys.readouterr().out
    assert "v15 against v14: promote" in out
    assert synced == [ids[0], ids[1]] * 2


@pytest.mark.parametrize(("base_rows", "suites", "promoted"), [(False, [14, 15], True), (True, [15], False)])
def test_the_gate_runs_the_base_first_only_when_the_table_lacks_it(tmp_path, monkeypatch, base_rows, suites, promoted):
    monkeypatch.chdir(tmp_path)
    (tmp_path / "v14.json").write_text(to_json(Policy(14)))
    (tmp_path / "v15.json").write_text(to_json(Policy(15)))
    table = tmp_path / "suite.md"
    if base_rows:
        suite_cmd.append(table, [suite.Result(14, c.name, f"old{i}", (5, 5), (5, 5)) for i, c in enumerate(suite.cells())])
    ran = []
    monkeypatch.setattr(suite_cmd, "sync_all", lambda run_ids: [])
    monkeypatch.setattr(antioch, "run_all", lambda c: ran.append(json.loads(c[c.index("--rows") + 1])) or
                        [f"{len(ran)}{i:031x}" for i in range(len(suite.cells()))])
    monkeypatch.setattr(antioch, "record", lambda run_id: {
        "params": suite.row(suite.cells()[int(run_id[1:], 16)], "{}", 5), "outcome": "passed",
        "results": {"stack_runs": 5, "stack_rate": 0.4, "placed_by_level": {"stack@0": "5/5"}}})
    assert suite_cmd.gate(tmp_path / "v14.json", tmp_path / "v15.json", "ses", 5, table=table) == promoted
    assert [json.loads(rows[0]["policy"])["version"] for rows in ran] == suites


@pytest.fixture
def one_good_cell(tmp_path, monkeypatch):
    """Antioch where only the first suite cell's run completes and every other run errors with no results."""
    monkeypatch.chdir(tmp_path)
    (tmp_path / "v14.json").write_text(to_json(Policy(14)))
    (tmp_path / "v15.json").write_text(to_json(Policy(15)))
    cells = suite.cells()
    ran = []

    def run_all(command):
        rows = json.loads(command[command.index("--rows") + 1])
        ran.append(rows)
        return [f"{len(ran)}{cells.index(suite.cell_from_params(r)):031x}" for r in rows]

    def record(run_id):
        i = int(run_id[1:], 16)
        good = i == 0
        return {"params": suite.row(cells[i], "{}", 5), "outcome": "passed" if good else "errored",
                "results": {"stack_runs": 5, "stack_rate": 1.0, "placed_by_level": {"stack@0": "5/5"}} if good else {}}

    monkeypatch.setattr(suite_cmd, "sync_all", lambda run_ids: [])
    monkeypatch.setattr(antioch, "run_all", run_all)
    monkeypatch.setattr(antioch, "record", record)
    return tmp_path / "suite.md", cells, ran


@pytest.mark.parametrize("baseline", [0, 1])
def test_one_good_cell_never_passes_the_gate_over_an_incomplete_baseline(one_good_cell, capsys, baseline):
    table, cells, ran = one_good_cell
    if baseline:
        suite_cmd.append(table, [suite.Result(14, cells[0].name, "old", (5, 5), (5, 5))])
    assert not suite_cmd.gate(table.parent / "v14.json", table.parent / "v15.json", "ses", 5, table=table)
    assert len(ran[0]) == len(cells) - baseline
    assert suite.INCOMPLETE in capsys.readouterr().out


def test_a_candidate_with_errored_cells_fails_a_complete_baseline(one_good_cell):
    table, cells, _ = one_good_cell
    suite_cmd.append(table, [suite.Result(14, c.name, f"old{i}", (0, 5), (0, 5)) for i, c in enumerate(cells)])
    assert not suite_cmd.gate(table.parent / "v14.json", table.parent / "v15.json", "ses", 5, table=table)


def test_a_failed_or_short_run_is_left_out_of_the_table(tmp_path, monkeypatch):
    cells = suite.cells((7,))
    records = [{"outcome": "failed", "results": {"stack_runs": 5, "placed_by_level": {"stack@0": "0/5"}}},
               {"outcome": "passed", "results": {"stack_runs": 2, "placed_by_level": {"stack@0": "2/2"}}}]
    monkeypatch.setattr(antioch, "run_all", lambda c: ["a" * 32, "b" * 32])
    monkeypatch.setattr(antioch, "record", lambda run_id: {"params": suite.row(cells["ab".index(run_id[0])], "{}", 5),
                                                          **records["ab".index(run_id[0])]})
    monkeypatch.setattr(suite_cmd, "sync_all", lambda run_ids: [])
    (tmp_path / "v15.json").write_text(to_json(Policy(15)))
    assert suite_cmd.run(tmp_path / "v15.json", "ses", cells, 5, "20m", tmp_path / "suite.md") == []
