import atexit
import sys
import time
import types
from pathlib import Path

import boto3
import pytest
from botocore.config import Config

from robot_loop.adapters.alloy import Alloy, _limit_s3, _upload, alloy_bundle
from robot_loop.adapters.local import Folder, upload
from robot_loop.application.publish import Fanout, publish_or_keep
from robot_loop.cmd import wiring
from robot_loop.domain.bundle import Telemetry
from robot_loop.domain.model import Block, Correction, Episode, Target

MANIFEST = "raw/fake/2026-12-05/abc/manifest.json"
FILES = {
    "raw/fake/2026-12-05/abc/episode.json": b'{"id":"abc"}',
    "raw/fake/2026-12-05/abc/episode.mcap": b"mcap",
    "raw/fake/2026-12-05/abc/images/after-cam.jpg": b"jpg",
    MANIFEST: b"{}",
}


@pytest.mark.parametrize(
    "key,files,expected",
    [
        (MANIFEST, FILES, {"metadata.json": b'{"id":"abc"}', "episode.mcap": b"mcap"}),
        ("raw/fake/2026-12-05/abc/labels/t/manifest.json", FILES, None),
        (MANIFEST, {MANIFEST: b"{}"}, None),
    ],
)
def test_alloy_gets_the_recording_and_the_episode_row(key, files, expected):
    assert alloy_bundle(files, key) == expected


def test_the_manifest_uploads_one_attempt_and_leaves_pictures_behind():
    sent = {}

    def upload(files, episode_id):
        sent["files"] = files
        sent["episode_id"] = episode_id

    sink = Alloy(upload)
    for key, body in FILES.items():
        sink.put(key, body, "application/octet-stream")
    assert sent == {
        "episode_id": "abc",
        "files": {"metadata.json": b'{"id":"abc"}', "episode.mcap": b"mcap"},
    }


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

    _upload({"metadata.json": b"{}", "episode.mcap": b"mcap"}, "abc")

    assert seen["base_url"] == host
    assert seen["path"] == "robot-loop/abc"
    assert seen["overwrite"] is False
    assert seen["timeout"] == 10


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

    _upload({"metadata.json": b"{}", "episode.mcap": b"mcap"}, "abc")

    assert [(name, body) for name, body, _ in sent] == [(n, b"mcap") for n in resent]
    for *_, kwargs in sent:
        assert kwargs["path"] == "robot-loop/abc"
        assert kwargs["timeout"] == 10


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
        _upload({"metadata.json": b"{}", "episode.mcap": b"mcap"}, "abc")


def test_the_sdks_s3_clients_time_out_in_ten_seconds_and_try_twice(monkeypatch):
    monkeypatch.setattr(boto3, "DEFAULT_SESSION", None)
    _limit_s3()
    client = boto3.client(
        "s3",
        region_name="us-east-1",
        aws_access_key_id="k",
        aws_secret_access_key="s",
        config=Config(signature_version="s3v4"),
    )
    config = client.meta.config
    assert (config.connect_timeout, config.read_timeout) == (10, 10)
    assert config.retries["total_max_attempts"] == 2
    monkeypatch.setattr(boto3, "DEFAULT_SESSION", None)


def test_an_unfinished_attempt_is_dropped_when_the_next_one_starts():
    sink = Alloy(lambda files, episode_id: None)
    sink.put("raw/fake/2026-12-05/old/episode.json", b"old", "application/json")
    sink.put("raw/fake/2026-12-05/old/images/before-cam.jpg", b"jpg", "image/jpeg")
    sink.put("raw/fake/2026-12-05/new/episode.json", b"new", "application/json")
    assert list(sink._files) == ["raw/fake/2026-12-05/new/episode.json"]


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

    class Later:
        def put(self, key, body, content_type):
            seen.append(key)

    fanout = Fanout((_Boom(), Later()))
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


def test_the_arm_does_not_wait_for_a_slow_alloy(tmp_path, monkeypatch):
    got = []

    class Slow:
        def put(self, key, body, content_type):
            time.sleep(1)
            got.append(key)

    monkeypatch.setenv("ALLOY_API_KEY", "x")
    monkeypatch.setattr(wiring, "r2", lambda: Folder(tmp_path))
    monkeypatch.setattr(wiring, "load_env", lambda: None)
    monkeypatch.setattr(atexit, "register", lambda *a: None)
    monkeypatch.setattr("robot_loop.adapters.alloy.Alloy", Slow)
    remote = wiring.remote(background=True)

    started = time.monotonic()
    prefix = publish_or_keep(Telemetry(_episode("e1")), remote, Folder(tmp_path / "x"), lambda s: None)
    assert time.monotonic() - started < 0.5
    assert (tmp_path / prefix / "manifest.json").exists()

    remote.sinks[1].close(timeout=10)
    assert got
