import json
import logging
import sys
import threading
import time
import types
from dataclasses import replace
from pathlib import Path

import boto3
import pytest
from botocore.config import Config

from robot_loop.adapters.alloy import (
    TIMEOUT,
    Alloy,
    _limit_s3,
    alloy_bundle,
    upload_recording,
)
from robot_loop.adapters.local import Folder, upload
from robot_loop.application.publish import (
    Fanout,
    Later,
    publish,
    publish_label,
    publish_or_keep,
)
from robot_loop.cmd import run_robot, wiring
from robot_loop.cmd.backfill_alloy import backfill
from robot_loop.domain.bundle import Telemetry, files
from robot_loop.domain.mcap_episode import mission_metadata
from robot_loop.domain.model import Block, Correction, Episode, Label, Target

pytestmark = pytest.mark.filterwarnings("ignore::pytest.PytestUnhandledThreadExceptionWarning")

MANIFEST = "raw/fake/2026-12-05/abc/manifest.json"
ROW = {"id": "abc", "source": "sim", "policy_version": 3, "outcome": "dropped", "cause": "drop_in_carry",
       "block": {"kind": "2x4", "colour": "red", "x": 1.0}, "moves": [{"answer": "arrived"}]}
FILTERS = json.dumps({
    "recording": "episode", "episode_id": "abc", "source": "sim", "batch_id": "", "policy_version": 3,
    "task": "place", "level": 0, "stack_id": "", "outcome": "dropped", "cause": "drop_in_carry",
    "labelled_by": "", "block": {"kind": "2x4", "colour": "red"},
}).encode()
FILES = {
    "raw/fake/2026-12-05/abc/episode.json": json.dumps(ROW).encode(),
    "raw/fake/2026-12-05/abc/episode.mcap": b"mcap",
    "raw/fake/2026-12-05/abc/images/after-cam.jpg": b"jpg",
    MANIFEST: b"{}",
}


@pytest.mark.parametrize(
    "key,files,expected",
    [
        (MANIFEST, FILES, {"metadata.json": FILTERS, "episode.mcap": b"mcap"}),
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
        "files": {"metadata.json": FILTERS, "episode.mcap": b"mcap"},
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

    payload = {"metadata.json": b"{}", "episode.mcap": b"mcap"}
    upload_recording(payload, "abc")

    assert [(name, body) for name, body, _ in sent] == [(n, payload[n]) for n in resent]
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


def test_required_alloy_failure_counts_failed_bundles_and_keeps_going(tmp_path):
    saved = tmp_path / "saved"
    for episode_id in ("e1", "e2"):
        publish_or_keep(Telemetry(_episode(episode_id)), None, Folder(saved), lambda s: None)
    r2 = Folder(tmp_path / "r2")
    assert upload(saved, Fanout((r2, _Boom()), require_all=True)) == (0, 2)
    assert len(r2.keys("raw", "manifest.json")) == 2


def test_required_alloy_rejects_a_missing_recording_but_accepts_a_retry():
    sent = []
    sink = Alloy(lambda files, name: sent.append(name), required=True)
    with pytest.raises(ValueError, match="episode.mcap"):
        sink.put(MANIFEST, b"{}", "application/json")
    for key, body in FILES.items():
        sink.put(key, body, "application/octet-stream")
    sink.put("raw/fake/2026-12-05/abc/labels/t/manifest.json", b"{}", "application/json")
    assert sent == ["abc"]


def test_required_alloy_needs_credentials_before_opening_r2(monkeypatch):
    monkeypatch.setattr(wiring, "load_env", lambda: None)
    monkeypatch.delenv("ALLOY_API_KEY", raising=False)
    monkeypatch.setattr(wiring, "r2", lambda: pytest.fail("R2 opened before preflight"))
    with pytest.raises(ValueError, match="ALLOY_API_KEY"):
        wiring.remote(require_alloy=True)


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


def test_a_full_queue_drops_the_newest_episode_and_logs_its_id(caplog):
    gate = threading.Event()
    done = []

    def slow(files, episode_id):
        gate.wait(5)
        done.append(episode_id)

    later = Later(slow, size=1)
    later({}, "e1")
    time.sleep(0.3)
    later({}, "e2")
    later({}, "e3")
    assert "Dropped episode e3" in caplog.text
    gate.set()
    later.close(5)
    assert done == ["e1", "e2"]


@pytest.mark.parametrize("crash", [Exception("down"), SystemExit()])
def test_close_logs_the_episodes_still_unsent(caplog, crash):
    gate = threading.Event()

    def stuck(files, episode_id):
        gate.wait(5)
        raise crash

    later = Later(stuck, size=4)
    later({}, "e1")
    time.sleep(0.3)
    later({}, "e2")
    with caplog.at_level(logging.WARNING):
        later.close(0.2)
    gate.set()
    assert "e1, e2" in caplog.text


def test_main_drains_alloy_before_it_returns(tmp_path, monkeypatch):
    sent = []
    closed = []

    class Body:
        def close(self):
            closed.append(list(sent))

    def slow_upload(files, episode_id):
        time.sleep(0.3)
        sent.append((episode_id, sorted(files)))

    def attempts(body, policy, targets, n, explore_mm, source, rng, keep, remote, local_sink, batch_id):
        for episode_id in ("e1", "e2"):
            publish_or_keep(Telemetry(_episode(episode_id), {"before-cam.jpg": b"jpg"}), remote, local_sink, print)
        return []

    monkeypatch.setenv("ALLOY_API_KEY", "x")
    monkeypatch.setattr(wiring, "r2", lambda: Folder(tmp_path / "r2"))
    monkeypatch.setattr(wiring, "load_env", lambda: None)
    monkeypatch.setattr(run_robot, "upload_recording", slow_upload)
    monkeypatch.setattr(run_robot, "RobotBody", lambda *a: Body())
    monkeypatch.setattr(run_robot, "Camera", lambda *a: None)  # never open the laptop's webcam
    monkeypatch.setattr(run_robot.calibration, "load", lambda p: types.SimpleNamespace(targets=(), stack=None, park=None))
    monkeypatch.setattr(run_robot.local, "load_policy", lambda p: None)
    monkeypatch.setattr(run_robot, "run", attempts)
    monkeypatch.setattr(
        sys, "argv", ["run_robot", "--policy", "p.json", "--suite", "test", "--out", str(tmp_path / "out")]
    )

    run_robot.main()

    both = [("e1", ["episode.mcap", "metadata.json"]), ("e2", ["episode.mcap", "metadata.json"])]
    assert sent == both
    assert closed == [both]


def test_the_alloy_backfill_sends_each_attempt_and_makes_a_missing_mcap(tmp_path):
    store = Folder(tmp_path)
    for episode_id in ("stored", "made", "broken"):
        ep = _episode(episode_id)
        publish(
            store,
            files(Telemetry(replace(ep, source="sim"), {"after-cam_a.jpg": b"jpg"})),
        )
    root = tmp_path / "raw/sim/2026-12-05"
    written = (root / "made/episode.mcap").read_bytes()
    (root / "made/episode.mcap").unlink()
    (root / "broken/episode.json").unlink()
    publish_label(
        store,
        replace(_episode("stored"), source="sim"),
        Label("stored", "placed", "", "op", "2026-12-06T00:00:00+00:00"),
    )
    sent = {}

    assert backfill(store, lambda files, name: sent.update({name: files}), "sim") == (
        2,
        1,
    )
    assert sorted(sent) == ["made", "stored"]
    assert sent["stored"]["episode.mcap"] == (root / "stored/episode.mcap").read_bytes()
    assert sent["made"]["episode.mcap"] == written
    row = json.loads((root / "made/episode.json").read_bytes())
    assert json.loads(sent["made"]["metadata.json"]) == mission_metadata(row)
