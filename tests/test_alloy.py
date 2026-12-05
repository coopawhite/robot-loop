import sys
import types

import pytest

from robot_loop.adapters.alloy import Alloy, alloy_bundle, upload_recording
from robot_loop.adapters.local import Folder
from robot_loop.application.publish import Fanout, publish_or_keep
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

    upload_recording({"metadata.json": b"{}", "episode.mcap": b"mcap"}, "abc")

    assert seen["base_url"] == host
    assert seen["path"] == "robot-loop/abc"
    assert seen["overwrite"] is False


class _Page(list):
    def __init__(self, names, token=None):
        super().__init__(
            types.SimpleNamespace(key=f"uploads/sdk-uploads/robot-loop/abc/{name}")
            for name in names
        )
        self.next_token = token


@pytest.mark.parametrize(
    "names,complete",
    [(("episode.mcap", "metadata.json"), True), (("metadata.json",), False)],
)
def test_a_repeated_upload_stays_only_when_the_recording_is_complete(
    monkeypatch, names, complete
):
    listed = {}

    def upload_folder(_folder, **_kwargs):
        raise storage.AlloyStorageConflictError("exists")

    def list_files(**kwargs):
        listed.update(kwargs)
        return _Page(names)

    storage = types.ModuleType("alloy.storage")
    storage.AlloyStorageConflictError = type(
        "AlloyStorageConflictError", (Exception,), {}
    )
    storage.upload_folder = upload_folder
    storage.list_files = list_files
    package = types.ModuleType("alloy")
    package.storage = storage
    monkeypatch.setitem(sys.modules, "alloy", package)
    monkeypatch.setitem(sys.modules, "alloy.storage", storage)
    monkeypatch.delenv("ALLOY_DATA_URL", raising=False)

    if complete:
        upload_recording({"metadata.json": b"{}", "episode.mcap": b"mcap"}, "abc")
    else:
        with pytest.raises(storage.AlloyStorageConflictError):
            upload_recording({"metadata.json": b"{}", "episode.mcap": b"mcap"}, "abc")
    assert listed["path"] == "robot-loop/abc"
    assert listed["base_url"] == "https://data.usealloy.ai"


def test_an_unfinished_attempt_is_dropped_when_the_next_one_starts():
    sink = Alloy(lambda files, episode_id: None)
    sink.put("raw/fake/2026-12-05/old/episode.json", b"old", "application/json")
    sink.put("raw/fake/2026-12-05/old/images/before-cam.jpg", b"jpg", "image/jpeg")
    sink.put("raw/fake/2026-12-05/new/episode.json", b"new", "application/json")
    assert list(sink._files) == ["raw/fake/2026-12-05/new/episode.json"]


def test_a_fanout_tries_every_sink_with_the_whole_bundle():
    seen = []

    class Ok:
        def put(self, key, body, content_type):
            seen.append(key)

    class Bad:
        def put(self, key, body, content_type):
            seen.append("bad")
            raise RuntimeError("down")

    fanout = Fanout((Ok(), Bad()))
    episode = "raw/fake/2026-12-05/abc/episode.json"
    fanout.put(episode, b"v", "application/json")
    with pytest.raises(RuntimeError, match="down"):
        fanout.put(MANIFEST, b"{}", "application/json")
    assert seen == [episode, MANIFEST, "bad"]
    assert fanout._pending == []


def test_a_failed_sink_stillupload_recordings_every_attempt_and_keeps_it_locally(tmp_path):
    uploaded = []

    def upload(files, episode_id):
        uploaded.append((episode_id, set(files)))

    class Down:
        def put(self, key, body, content_type):
            raise OSError("r2 down")

    alloy = Alloy(upload)
    remote = Fanout((Down(), alloy))
    ids = ("e1", "e2", "e3")
    for episode_id in ids:
        episode = Episode(
            episode_id,
            "fake",
            0,
            "2026-12-05T01:00:00+00:00",
            Block("red", "cube", 0, 0, 0, 60),
            Target(1, 1),
            Correction(),
            "placed",
        )
        publish_or_keep(
            Telemetry(episode, {"before-cam.jpg": b"jpg"}),
            remote,
            Folder(tmp_path),
            lambda s: None,
        )

    assert uploaded == [
        (episode_id, {"metadata.json", "episode.mcap"}) for episode_id in ids
    ]
    assert alloy._files == {}
    for episode_id in ids:
        root = tmp_path / "raw/fake/2026-12-05" / episode_id
        assert (root / "manifest.json").is_file()
        assert (root / "episode.mcap").is_file()
        assert (root / "images/before-cam.jpg").is_file()
