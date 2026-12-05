"""Pushes one attempt's recording into Alloy Storage.

Alloy accepts an MCAP and a JSON sidecar whose name contains "metadata", whose keys become mission filters.
"""

import json
import os
import tempfile
from functools import cache
from pathlib import Path

from robot_loop.domain.mcap_episode import mission_metadata

TIMEOUT = 10
METADATA = "metadata.json"


def alloy_bundle(files: dict[str, bytes], manifest_key: str) -> dict[str, bytes] | None:
    """The recording and its mission filters, or nothing when this manifest is not an attempt."""
    if "/labels/" in manifest_key:
        return None
    prefix = manifest_key.rsplit("/", 1)[0] + "/"
    episode, mcap = (
        files.get(prefix + "episode.json"),
        files.get(prefix + "episode.mcap"),
    )
    if episode is None or mcap is None:
        return None
    return {"metadata.json": json.dumps(mission_metadata(json.loads(episode))).encode(), "episode.mcap": mcap}


class Alloy:
    """Buffers one bundle and uploads it when its manifest arrives."""

    def __init__(self, upload=None, *, required=False):
        self._files: dict[str, bytes] = {}
        self._upload = upload or upload_recording
        self._required = required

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
        elif self._required and "/labels/" not in key:
            raise ValueError(f"Alloy needs episode.json and episode.mcap for {key}")


def upload_recording(files: dict[str, bytes], name: str) -> None:
    """Uploads an MCAP and its metadata.json to robot-loop/<name>; a complete earlier upload counts as done."""
    from alloy import storage

    _limit_s3()
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        for file, body in files.items():
            (root / file).write_bytes(body)
        # alloy-sdk 0.1.5 has no default data host, and it cannot overwrite.
        path = f"robot-loop/{name}"
        base_url = os.environ.get("ALLOY_DATA_URL") or "https://data.usealloy.ai"
        try:
            storage.upload_folder(
                str(root),
                path=path,
                base_url=base_url,
                overwrite=False,
                timeout=TIMEOUT,
            )
        except storage.AlloyStorageConflictError:
            stored = _stored(storage, path, base_url)
            if not stored.intersection(files):
                raise
            for file in sorted(files, key=lambda file: (file != METADATA, file)):
                if file not in stored:
                    storage.upload_file(
                        str(root / file),
                        path=path,
                        base_url=base_url,
                        overwrite=False,
                        timeout=TIMEOUT,
                    )


def _stored(storage, path: str, base_url: str) -> set[str]:
    """The file names this path already holds."""
    found, token = set(), None
    while True:
        page = storage.list_files(
            path=path,
            base_url=base_url,
            recursive=True,
            continuation_token=token,
            timeout=TIMEOUT,
        )
        found.update(Path(item.key).name for item in page)
        token = page.next_token
        if not token:
            return found


@cache
def _limit_s3() -> None:
    """Gives the SDK's S3 clients the same timeout and at most two attempts."""
    import boto3
    from botocore.config import Config
    from botocore.session import get_session

    session = get_session()
    session.set_default_client_config(
        Config(
            connect_timeout=TIMEOUT,
            read_timeout=TIMEOUT,
            retries={"mode": "standard", "total_max_attempts": 2},
        )
    )
    boto3.setup_default_session(botocore_session=session)
