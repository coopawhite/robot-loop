
import pytest

from robot_loop.adapters.basin import episode_from_row, episodes_sql
from robot_loop.adapters.bundles import BundleReader
from robot_loop.adapters.local import Folder, RowReader, append_rows
from robot_loop.application.publish import publish_label, publish_telemetry
from robot_loop.domain.bundle import Telemetry
from robot_loop.domain.labels import first_label, relabel
from robot_loop.domain.learn import train
from robot_loop.domain.model import Block, Correction, Episode, Label, Target
from robot_loop.domain.policy import Policy

CUBE = Block("red", "cube", -200.0, 300.0, 0.0, 60.0)


def episode(id="a", source="robot", outcome="placed", time="2026-12-05T00:00:00+00:00", dx=0.0):
    return Episode(id, source, 0, time, CUBE, Target(-200.0, 600.0), Correction(dx, 0.0), outcome)


def publish(root, *eps):
    for ep in eps:
        publish_telemetry(Folder(root), Telemetry(ep))


def test_few_real_attempts_outweigh_many_simulated_ones():
    real = [episode(f"r{i}", "robot", dx=10.0) for i in range(3)]
    sim = [episode(f"s{i}", "sim", dx=0.0) for i in range(30)]
    dx = train(real + sim, Policy(version=0)).correction(CUBE).dx
    assert dx == pytest.approx(10 * 3 / (3 + 30 * 0.2))
    assert dx > 3.0


def test_weights_are_configurable():
    eps = [episode(f"r{i}", "robot", dx=10.0) for i in range(3)] + [
        episode(f"s{i}", "sim", dx=0.0) for i in range(3)
    ]
    even = train(eps, Policy(version=0), weights={"sim": 1.0}).correction(CUBE).dx
    assert even == pytest.approx(5.0)


def test_bundle_reader_applies_the_newest_label_and_filters(tmp_path):
    first = episode("a", outcome="not_lifted")
    other = episode("b", "sim", time="2026-12-04T00:00:00+00:00")
    publish(tmp_path, first, other)
    publish_label(Folder(tmp_path), first, Label("a", "not_lifted", "seal_fail", "operator", "2026-12-05T01:00:00+00:00"))
    reader = BundleReader(Folder(tmp_path))
    assert {e.id: e.cause for e in reader.episodes()} == {"a": "seal_fail", "b": ""}
    assert [e.id for e in reader.episodes(sources=("sim",))] == ["b"]
    assert [e.id for e in reader.episodes(since="2026-12-05T00:00:00+00:00")] == ["a"]
    assert [e.id for e in reader.episodes(episode_id="b")] == ["b"]
    assert reader.reviews() == []


def test_the_bundle_reader_skips_and_counts_bundles_with_an_unknown_task(tmp_path):
    publish(tmp_path, episode("a"), episode("b"), episode("c"))
    for id in ("b", "c"):
        [path] = [p for p in tmp_path.rglob("episode.json") if p.parent.name == id]
        path.write_text(path.read_text().replace('"task": "place"', '"task": "juggle"'))
    said = []
    assert [e.id for e in BundleReader(Folder(tmp_path), say=said.append).episodes()] == ["a"]
    assert said[-1] == "skipped 2 bundles with task juggle"


def test_a_label_bundle_never_touches_the_attempts_files(tmp_path):
    judged = episode("a", outcome="not_lifted")
    publish(tmp_path, judged)
    before = {p: p.read_bytes() for p in tmp_path.rglob("*") if p.is_file()}
    new = relabel(first_label(judged), "triage-agent", "2026-12-05T02:00:00+00:00", cause="seal_fail", note="dirty cup")
    publish_label(Folder(tmp_path), judged, new)
    assert all(p.read_bytes() == body for p, body in before.items())
    [row] = BundleReader(Folder(tmp_path)).episodes()
    assert (row.cause, row.labelled_by, row.note) == ("seal_fail", "triage-agent", "dirty cup")


def test_the_newest_of_several_labels_wins(tmp_path):
    judged = episode("a", outcome="not_lifted")
    publish(tmp_path, judged)
    for at, cause in (("2026-12-05T03:00:00+00:00", "cup_offset"), ("2026-12-05T02:00:00+00:00", "seal_fail")):
        publish_label(Folder(tmp_path), judged, Label("a", "not_lifted", cause, "operator", at))
    [row] = BundleReader(Folder(tmp_path)).episodes()
    assert row.cause == "cup_offset"


def test_triage_agent_cannot_override_the_operator():
    current = Label("a", "not_lifted", "vision_miss", "operator", "2026-12-05T01:00:00+00:00")
    with pytest.raises(ValueError):
        relabel(current, "triage-agent", "2026-12-06T00:00:00+00:00", cause="seal_fail")


def test_table_row_becomes_an_episode():
    row = {
        "episode_id": "a", "source": "robot", "policy_version": 2, "started_at": "2026-12-05 00:00:00",
        "block_colour": "red", "block_kind": "cube", "block_x": 1, "block_y": 2, "block_angle": 0, "block_top": 60,
        "target_x": 3, "target_y": 4, "target_angle": 0, "correction_dx": 1.5, "correction_dy": 0, "correction_angle": 0,
        "outcome": "placed", "cause": None, "labelled_by": "judge", "note": None, "truth": '{"x": 1}',
    }
    ep = episode_from_row(row)
    assert (ep.reward, ep.correction.dx, ep.cause, ep.truth) == (1, 1.5, "", {"x": 1})
    assert (ep.task, ep.level, ep.place, ep.seen) == ("place", 0, Correction(), [])


def test_a_stack_step_row_keeps_its_level_surface_place_correction_and_what_was_seen():
    row = {
        "episode_id": "a", "source": "sim", "policy_version": 0, "started_at": "2026-12-05 00:00:00",
        "block_colour": "yellow", "block_kind": "yellow_2x4", "block_x": 0, "block_y": 280, "block_angle": 0,
        "block_top": 38.4, "target_x": -200, "target_y": 440, "target_angle": 0, "target_surface": 153.6,
        "correction_dx": 0, "correction_dy": 0, "correction_angle": 0, "place_dx": 1.0, "place_dy": -1.0,
        "place_angle": 0.0, "place_press": 2.0, "task": "stack", "level": 2, "stack_id": "s1",
        "seen": '[{"kind": "yellow_2x4", "x": -199.0, "y": 441.0}]',
        "outcome": "placed", "cause": None, "labelled_by": "judge", "note": None, "truth": None,
    }
    ep = episode_from_row(row)
    assert (ep.task, ep.level, ep.stack_id, ep.target.surface) == ("stack", 2, "s1", 153.6)
    assert ep.place == Correction(1.0, -1.0, 0.0, 2.0)
    assert ep.seen == [{"kind": "yellow_2x4", "x": -199.0, "y": 441.0}]


def test_basin_sql_quotes_values():
    sql = episodes_sql("2026-12-05T00:00:00+00:00", ("sim",), "x'y")
    assert "source IN ('sim')" in sql and "episode_id = 'x''y'" in sql and "2026-12-05 00:00:00" in sql


def test_bundle_reader_says_how_much_it_will_read_before_reading(tmp_path):
    first = episode("a", outcome="not_lifted")
    publish(tmp_path, first, episode("b", "sim"), episode("c", "sim"))
    publish_label(Folder(tmp_path), first, Label("a", "not_lifted", "seal_fail", "operator", "2026-12-05T01:00:00+00:00"))
    said = []
    BundleReader(Folder(tmp_path), say=said.append).episodes(sources=("robot",))
    BundleReader(Folder(tmp_path), say=said.append).episodes()
    assert said == ["reading 1 attempts and 1 labels from robot", "reading 3 attempts and 1 labels from robot, sim, fake"]


def test_report_reads_only_the_named_sources(monkeypatch, capsys):
    from robot_loop.cmd import report

    asked = []

    class Reader:
        def episodes(self, since=None, sources=()):
            asked.append(sources)
            return []

        def reviews(self, since=None):
            return []

    monkeypatch.setattr(report.wiring, "open_reader", lambda kind, root: Reader())
    monkeypatch.setattr("sys.argv", ["report", "--from", "r2", "--source", "robot"])
    report.main()
    assert asked == [("robot",)]


@pytest.mark.parametrize(
    ("since", "sources", "ids"),
    [(None, (), {"a", "b"}), (None, ("sim",), {"b"}), ("2026-12-05T12:00:00+00:00", (), {"b"})],
)
def test_row_reader_keeps_the_last_row_of_each_attempt_from_dated_files_only(tmp_path, since, sources, ids):
    append_rows(tmp_path / "2026-12-05.jsonl", [episode("a", outcome="dropped"), episode("a", outcome="placed")])
    append_rows(tmp_path / "2026-12-06.jsonl", [episode("b", "sim", time="2026-12-06T00:00:00+00:00")])
    (tmp_path / "interrupted.jsonl").write_text('{"moves": []}\n')
    found = {ep.id: ep for ep in RowReader(tmp_path).episodes(since, sources)}
    assert set(found) == ids
    assert all(ep.outcome == "placed" for ep in found.values())
