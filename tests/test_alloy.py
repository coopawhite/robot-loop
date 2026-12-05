import io
import json
import sys
import types
from dataclasses import replace
from pathlib import Path

import boto3
import pytest
from botocore.config import Config
from mcap.reader import make_reader

from robot_loop.adapters.alloy import (
    TIMEOUT,
    _limit_s3,
    seal_archive,
    seal_run,
    upload_recording,
)
from robot_loop.adapters.local import Folder, upload
from robot_loop.application.publish import (
    Fanout,
    publish,
    publish_label,
    publish_or_keep,
)
from robot_loop.cmd import run_robot, sync_sim, wiring
from robot_loop.cmd.backfill_alloy import backfill
from robot_loop.domain.bundle import Telemetry, files
from robot_loop.domain.mcap_episode import ns
from robot_loop.domain.model import Block, Correction, Episode, Label, Target

MANIFEST = "raw/fake/2026-12-05/abc/manifest.json"


@pytest.mark.parametrize(
    "configured,host",
    [
        (None, "https://data.usealloy.ai"),
        ("https://data-dev.usealloy.ai", "https://data-dev.usealloy.ai"),
    ],
)
def test_upload_uses_the_data_host(monkeypatch, configured, host):
    seen = {}

    def upload_folder(_folder, **kwargs):
        seen.update(kwargs)

    storage = types.ModuleType("alloy.storage")
    storage.upload_folder = upload_folder
    package = types.ModuleType("alloy")
    package.storage = storage
    monkeypatch.setitem(sys.modules, "alloy", package)
    monkeypatch.setitem(sys.modules, "alloy.storage", storage)
    if configured is None:
        monkeypatch.delenv("ALLOY_DATA_URL", raising=False)
    else:
        monkeypatch.setenv("ALLOY_DATA_URL", configured)

    upload_recording({"metadata.json": b"{}", "episode.mcap": b"mcap"}, "abc")

    assert seen["base_url"] == host
    assert seen["path"] == "robot-loop/abc"
    assert seen["overwrite"] is False
    assert seen["timeout"] == TIMEOUT


class _Page(list):
    def __init__(self, names, token=None):
        super().__init__(
            types.SimpleNamespace(key=f"uploads/sdk-uploads/robot-loop/abc/{name}")
            for name in names
        )
        self.next_token = token


@pytest.mark.parametrize(
    "names,resent",
    [
        (("episode.mcap", "metadata.json"), []),
        (("metadata.json",), ["episode.mcap"]),
        (("episode.mcap",), ["metadata.json"]),
    ],
)
def test_a_repeated_upload_sends_only_what_is_missing(monkeypatch, names, resent):
    sent = []

    def upload_folder(_folder, **_kwargs):
        raise storage.AlloyStorageConflictError("exists")

    def upload_file(local_path, **kwargs):
        sent.append((Path(local_path).name, Path(local_path).read_bytes(), kwargs))

    storage = types.ModuleType("alloy.storage")
    storage.AlloyStorageConflictError = type(
        "AlloyStorageConflictError", (Exception,), {}
    )
    storage.upload_folder = upload_folder
    storage.upload_file = upload_file
    storage.list_files = lambda **_kwargs: _Page(names)
    package = types.ModuleType("alloy")
    package.storage = storage
    monkeypatch.setitem(sys.modules, "alloy", package)
    monkeypatch.setitem(sys.modules, "alloy.storage", storage)
    monkeypatch.delenv("ALLOY_DATA_URL", raising=False)

    upload_recording({"metadata.json": b"{}", "episode.mcap": b"mcap"}, "abc")

    assert [(name, body) for name, body, _ in sent] == [(n, b"{}" if n == "metadata.json" else b"mcap") for n in resent]
    for *_, kwargs in sent:
        assert kwargs["path"] == "robot-loop/abc"
        assert kwargs["timeout"] == TIMEOUT


def test_a_conflict_with_nothing_stored_is_raised(monkeypatch):
    storage = types.ModuleType("alloy.storage")
    storage.AlloyStorageConflictError = type(
        "AlloyStorageConflictError", (Exception,), {}
    )

    def upload_folder(_folder, **_kwargs):
        raise storage.AlloyStorageConflictError("exists")

    storage.upload_folder = upload_folder
    storage.list_files = lambda **_kwargs: _Page(())
    package = types.ModuleType("alloy")
    package.storage = storage
    monkeypatch.setitem(sys.modules, "alloy", package)
    monkeypatch.setitem(sys.modules, "alloy.storage", storage)

    with pytest.raises(storage.AlloyStorageConflictError):
        upload_recording({"metadata.json": b"{}", "episode.mcap": b"mcap"}, "abc")


def test_the_sdks_s3_clients_time_out_and_try_twice(monkeypatch):
    monkeypatch.setattr(boto3, "DEFAULT_SESSION", None)
    _limit_s3.cache_clear()
    _limit_s3()
    client = boto3.client(
        "s3",
        region_name="us-east-1",
        aws_access_key_id="k",
        aws_secret_access_key="s",
        config=Config(signature_version="s3v4"),
    )
    config = client.meta.config
    assert (config.connect_timeout, config.read_timeout) == (TIMEOUT, TIMEOUT)
    assert config.retries["total_max_attempts"] == 2
    monkeypatch.setattr(boto3, "DEFAULT_SESSION", None)
    _limit_s3.cache_clear()


def _episode(episode_id):
    return Episode(
        episode_id,
        "fake",
        0,
        "2026-12-05T01:00:00+00:00",
        Block("red", "cube", 0, 0, 0, 60),
        Target(1, 1),
        Correction(),
        "placed",
    )


class _Boom:
    def put(self, key, body, content_type):
        raise RuntimeError("alloy down")


def test_a_failed_later_sink_is_logged_and_never_raised(caplog):
    r2 = {}

    class Store:
        def put(self, key, body, content_type):
            r2[key] = body

    fanout = Fanout((Store(), _Boom()))
    fanout.put(MANIFEST, b"{}", "application/json")
    assert MANIFEST in r2
    assert "_Boom failed" in caplog.text


def test_the_first_sink_failing_is_raised_and_the_rest_are_skipped():
    seen = []

    class Spy:
        def put(self, key, body, content_type):
            seen.append(key)

    fanout = Fanout((_Boom(), Spy()))
    with pytest.raises(RuntimeError, match="alloy down"):
        fanout.put(MANIFEST, b"{}", "application/json")
    assert seen == []
    assert fanout._pending == []


def test_alloy_failing_stops_neither_r2_nor_the_backfill(tmp_path):
    saved = tmp_path / "saved"
    for episode_id in ("e1", "e2", "e3"):
        publish_or_keep(
            Telemetry(_episode(episode_id), {"before-cam.jpg": b"jpg"}),
            None,
            Folder(saved),
            lambda s: None,
        )
    r2 = Folder(tmp_path / "r2")

    assert upload(saved, Fanout((r2, _Boom()))) == (3, 0)
    assert len(r2.keys("raw", "manifest.json")) == 3


def test_the_backfill_carries_on_past_a_bundle_r2_rejects(tmp_path):
    saved = tmp_path / "saved"
    for episode_id in ("e1", "e2", "e3"):
        publish_or_keep(Telemetry(_episode(episode_id)), None, Folder(saved), lambda s: None)
    r2 = Folder(tmp_path / "r2")

    class Picky:
        def put(self, key, body, content_type):
            if "/e2/" in key:
                raise OSError("r2 down")
            r2.put(key, body, content_type)

    assert upload(saved, Picky()) == (2, 1)


@pytest.mark.parametrize("remote,name", [(Fanout((_Boom(),)), "_Boom"), (_Boom(), "_Boom")])
def test_the_fallback_message_names_the_sink_that_failed(tmp_path, remote, name):
    said = []
    publish_or_keep(Telemetry(_episode("e1")), remote, Folder(tmp_path), said.append)
    assert name in said[0]


def _capture(sent):
    def upload(bundle, name):
        sent[name] = (json.loads(bundle["metadata.json"]), bundle["run.mcap"].read_bytes())

    return upload


def test_main_saves_attempts_and_publishes_one_run(tmp_path, monkeypatch):
    sent = {}
    events = []

    class Body:
        def close(self):
            events.append("closed")

    def upload(bundle, name):
        assert events == ["closed"]
        _capture(sent)(bundle, name)

    def attempts(body, policy, targets, n, explore_mm, source, rng, keep, remote, local_sink, batch_id):
        for episode_id in ("e1", "e2"):
            episode = replace(_episode(episode_id), batch_id=batch_id)
            keep(episode)
            publish_or_keep(Telemetry(episode), remote, local_sink, print)
            assert not sent

    monkeypatch.setenv("ALLOY_API_KEY", "x")
    r2 = Folder(tmp_path / "r2")
    monkeypatch.setattr(wiring, "r2", lambda: r2)
    monkeypatch.setattr("robot_loop.adapters.alloy.upload_recording", upload)
    monkeypatch.setattr(run_robot, "RobotBody", lambda *a: Body())
    monkeypatch.setattr(run_robot, "Camera", lambda *a: None)
    monkeypatch.setattr(run_robot.calibration, "load", lambda p: types.SimpleNamespace(targets=(), stack=None, park=None))
    monkeypatch.setattr(run_robot.local, "load_policy", lambda p: None)
    monkeypatch.setattr(run_robot, "run", attempts)
    monkeypatch.setattr(
        sys, "argv", ["run_robot", "--policy", "p.json", "--suite", "test", "--out", str(tmp_path / "out")]
    )

    run_robot.main()

    assert len(r2.keys("raw", "manifest.json")) == 2
    (meta, data), = sent.values()
    assert meta["recording"] == "run"
    assert meta["attempts"] == 2
    assert len(list(make_reader(io.BytesIO(data)).iter_messages(topics="/episode"))) == 2


def test_backfill_keeps_run_timing_and_restores_an_old_attempt_mcap(tmp_path):
    store = Folder(tmp_path)
    first = replace(_episode("first"), source="sim", batch_id="batch", stack_id="stack",
                    time="2026-12-05T23:59:58+00:00", ended_at="2026-12-05T23:59:59+00:00")
    last = replace(first, id="last", level=1,
                   time="2026-12-06T00:00:15+00:00", ended_at="2026-12-06T00:00:17+00:00")
    for ep in (first, last):
        publish(store, files(Telemetry(ep, {"after-cam_a.jpg": b"jpg"})))
    seal_archive(store, store.keys("raw/sim/", "manifest.json"))
    (tmp_path / "raw/sim/2026-12-06/last/episode.mcap").unlink()
    publish_label(store, last, Label("last", "placed", "", "op", "2026-12-06T00:05:00+00:00"))
    sent = {}

    assert backfill(store, _capture(sent), "sim", since="2026-12-06") == (1, 0)
    assert backfill(store, _capture(sent), "sim") == (1, 0)
    (meta, data), = sent.values()
    assert meta["batch_id"] == "batch"
    assert meta["attempts"] == 2
    reader = make_reader(io.BytesIO(data))
    stats = reader.get_summary().statistics
    assert stats.message_end_time - stats.message_start_time == 19_000_000_000
    entries = [(m.log_time, json.loads(m.data)) for _, _, m in reader.iter_messages(topics="/run/attempt")]
    assert [(t, row["episode_id"], row["stack_id"], row["level"]) for t, row in entries] == [
        (ns(first.time), "first", "stack", 0), (ns(last.time), "last", "stack", 1),
    ]
    assert len(list(reader.iter_messages(topics="/camera/cam_a"))) == 2


def test_backfill_does_not_upload_an_incomplete_run_or_guess_a_legacy_boundary(tmp_path):
    store = Folder(tmp_path)
    for episode_id, batch in (("first", "batch"), ("broken", "batch"), ("legacy1", ""), ("legacy2", "")):
        episode = replace(_episode(episode_id), source="sim", batch_id=batch)
        publish(store, files(Telemetry(episode)))
    seal_archive(store, store.keys("raw/sim/", "manifest.json"))
    (tmp_path / "raw/sim/2026-12-05/broken/episode.json").unlink()
    sent = {}

    assert backfill(store, _capture(sent), "sim") == (2, 1)
    assert all(meta["attempts"] == 1 and not meta["batch_id"] for meta, _ in sent.values())


def test_sync_sim_retries_alloy_for_each_policy_even_when_r2_already_has_the_attempts(tmp_path, monkeypatch):
    unpacked = tmp_path / "unpacked"
    r2 = Folder(tmp_path / "r2")
    for name in ("v0", "v1"):
        ep = replace(_episode(name), source="sim", batch_id=f"scenario-{name}")
        publish(Folder(unpacked / name / "telemetry"), files(Telemetry(ep)))
        publish(r2, files(Telemetry(ep)))
    sent = {}
    monkeypatch.setenv("ALLOY_API_KEY", "x")
    monkeypatch.setattr(wiring, "load_env", lambda: None)
    monkeypatch.setattr(wiring, "r2", lambda: r2)
    monkeypatch.setattr(sync_sim, "download", lambda *_: None)
    monkeypatch.setattr(sync_sim, "extract", lambda *_: unpacked)
    monkeypatch.setattr("robot_loop.adapters.alloy.upload_recording", _capture(sent))
    monkeypatch.setattr(sys, "argv", ["sync_sim", "scenario", "--runs", str(tmp_path / "rows"), "--require-alloy"])

    assert sync_sim.main() == 0
    assert {meta["batch_id"] for meta, _ in sent.values()} == {"scenario-v0", "scenario-v1"}


def test_backfill_waits_for_the_complete_run_inventory(tmp_path):
    store = Folder(tmp_path)
    base = replace(_episode("first"), source="sim", batch_id="batch")
    second = replace(base, id="second")
    sent = {}
    publish(store, files(Telemetry(base)))

    assert backfill(store, _capture(sent), "sim") == (0, 0)
    keys = [f"raw/sim/2026-12-05/{episode.id}/manifest.json" for episode in (base, second)]
    seal_run(store, "sim", "batch", keys)
    assert backfill(store, _capture(sent), "sim") == (0, 1)
    assert not sent

    publish(store, files(Telemetry(second)))
    assert backfill(store, _capture(sent), "sim") == (1, 0)
    (meta, _), = sent.values()
    assert meta["attempts"] == 2


@pytest.mark.parametrize(
    "existing,repairs",
    [
        ({"metadata.json": b'{"attempts": 1}'}, None),
        ({"metadata.json": b'{"attempts": 2}'}, ["run.mcap"]),
        ({"metadata.json": b'{"attempts": 2}', "run.mcap": b"partial"}, None),
        ({"metadata.json": b'{"attempts": 2}', "run.mcap": b"whole"}, []),
        ({"run.mcap": b"partial"}, None),
        ({"run.mcap": b"whole"}, ["metadata.json"]),
    ],
)
def test_run_upload_checks_existing_content_before_repair(monkeypatch, existing, repairs):
    storage = types.ModuleType("alloy.storage")
    storage.AlloyStorageConflictError = type("AlloyStorageConflictError", (Exception,), {})

    def conflict(*_args, **_kwargs):
        raise storage.AlloyStorageConflictError("exists")

    def download(key, destination, **_kwargs):
        destination.write_bytes(existing[Path(key).name])

    sent = []
    storage.upload_folder = conflict
    storage.list_files = lambda **_kwargs: _Page(existing)
    storage.download_file = download
    storage.upload_file = lambda local_path, **_kwargs: sent.append(Path(local_path).name)
    package = types.ModuleType("alloy")
    package.storage = storage
    monkeypatch.setitem(sys.modules, "alloy", package)
    monkeypatch.setitem(sys.modules, "alloy.storage", storage)
    files_to_send = {"metadata.json": b'{"attempts": 2}', "run.mcap": b"whole"}

    if repairs is None:
        with pytest.raises(ValueError, match="existing Alloy recording differs"):
            upload_recording(files_to_send, "abc")
        assert not sent
    else:
        upload_recording(files_to_send, "abc")
        assert sent == repairs
