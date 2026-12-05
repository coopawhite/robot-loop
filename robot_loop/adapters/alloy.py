"""Pushes one attempt's recording, or one session's, into Alloy Storage.

Alloy accepts an MCAP and a JSON sidecar whose name contains "metadata". Pictures stay in R2.
"""

import os
import tempfile
from pathlib import Path


def alloy_bundle(files: dict[str, bytes], manifest_key: str) -> dict[str, bytes] | None:
    """The recording and the episode row, or nothing when this manifest is not an attempt."""
    if "/labels/" in manifest_key:
        return None
    prefix = manifest_key.rsplit("/", 1)[0] + "/"
    episode, mcap = (
        files.get(prefix + "episode.json"),
        files.get(prefix + "episode.mcap"),
    )
    if episode is None or mcap is None:
        return None
    return {"metadata.json": episode, "episode.mcap": mcap}


class Alloy:
    """Buffers one bundle and uploads it when its manifest arrives."""

    def __init__(self, upload=None):
        self._files: dict[str, bytes] = {}
        self._upload = upload or upload_recording

    def put(self, key: str, body: bytes, content_type: str) -> None:
        group = "/".join(key.split("/")[:4]) + "/"
        for name in [k for k in self._files if not k.startswith(group)]:
            del self._files[name]
        self._files[key] = body
        if not key.endswith("/manifest.json"):
            return
        bundle = alloy_bundle(self._files, key)
        prefix = key.rsplit("/", 1)[0] + "/"
        for name in [k for k in self._files if k.startswith(prefix)]:
            del self._files[name]
        if bundle is not None:
            self._upload(bundle, key.split("/")[3])


def upload_recording(files: dict[str, bytes], name: str) -> None:
    """Uploads an MCAP and its metadata.json to robot-loop/<name>; a complete earlier upload counts as done."""
    from alloy import storage

    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        for file, body in files.items():
            (root / file).write_bytes(body)
        # alloy-sdk 0.1.5 has no default data host, and it cannot overwrite.
        path = f"robot-loop/{name}"
        base_url = os.environ.get("ALLOY_DATA_URL") or "https://data.usealloy.ai"
        try:
            storage.upload_folder(
                str(root), path=path, base_url=base_url, overwrite=False
            )
        except storage.AlloyStorageConflictError:
            if not _stored(storage, path, base_url, set(files)):
                raise


def _stored(storage, path: str, base_url: str, names: set[str]) -> bool:
    """Whether this path already holds every named file."""
    found, token = set(), None
    while True:
        page = storage.list_files(
            path=path, base_url=base_url, recursive=True, continuation_token=token
        )
        found.update(Path(item.key).name for item in page)
        token = page.next_token
        if not token:
            return names <= found
