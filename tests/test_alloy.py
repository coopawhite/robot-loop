import pytest

from robot_loop.adapters.alloy import Alloy, alloy_bundle
from robot_loop.application.publish import Fanout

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


def test_a_fanout_tries_every_sink():
    seen = []

    class Ok:
        def put(self, key, body, content_type):
            seen.append(key)

    class Bad:
        def put(self, key, body, content_type):
            seen.append("bad")
            raise RuntimeError("down")

    with pytest.raises(RuntimeError, match="down"):
        Fanout((Ok(), Bad())).put("k", b"v", "text/plain")
    assert seen == ["k", "bad"]
