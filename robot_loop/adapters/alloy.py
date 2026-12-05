"""Publishes run and session recordings to Alloy Storage.

Alloy accepts an MCAP and a JSON sidecar whose name contains "metadata", whose keys become mission filters.
"""

import json
import logging
import os
import shutil
import tempfile
from collections import defaultdict
from functools import cache
from hashlib import sha256
from pathlib import Path

from robot_loop.domain.bundle import episode_mcap
from robot_loop.domain.mcap_episode import encode_run, ns

TIMEOUT = 10
METADATA = "metadata.json"


log = logging.getLogger(__name__)


def publish_runs(store, manifests, upload, since: str = "") -> tuple[int, int]:
    """Publishes one recording per batch from complete attempt manifests."""
    groups = defaultdict(list)
    invalid = set()
    sent = failed = 0
    for key in sorted(set(manifests)):
        if "/labels/" in key:
            continue
        prefix = key.rsplit("/", 1)[0] + "/"
        group = None
        try:
            manifest = json.loads(store.get(key))
            source = manifest.get("source") or key.split("/")[1]
            episode_id = manifest.get("episode_id") or key.split("/")[3]
            batch_id = manifest.get("batch_id", "")
            if batch_id:
                group = (source, batch_id, "")
            raw = store.get(prefix + "episode.json")
            row = json.loads(raw)
            batch_id = row.get("batch_id") or batch_id
            group = (row.get("source") or source, batch_id, "" if batch_id else episode_id)
            groups[group].append((ns(row["time"]), row, raw, prefix, manifest))
        except Exception as e:  # noqa: BLE001 - an unreadable batch must not stop other uploads
            log.warning("%s failed: %r", key, e)
            if group is None:
                failed += 1
            else:
                invalid.add(group)

    failed += len(invalid)
    for group, episodes in groups.items():
        if group in invalid or (since and all(row["time"][:10] < since for _, row, *_ in episodes)):
            continue
        source, batch_id, _ = group
        episodes.sort(key=lambda entry: (entry[0], entry[1]["id"]))
        rows = [row for _, row, *_ in episodes]
        metadata = {
            "recording": "run", "source": source, "batch_id": batch_id,
            "started_at": rows[0]["time"],
            "ended_at": max((r.get("ended_at") or r["time"] for r in rows), key=ns),
            "attempts": len(rows),
            "failed_attempts": sum(r["outcome"] != "placed" for r in rows),
        }
        for field in ("task", "policy_version"):
            values = {r[field] for r in rows if field in r}
            if len(values) == 1:
                metadata[field] = values.pop()
        digest = sha256(json.dumps(group).encode()).hexdigest()[:24]
        name = f"run-{digest}"
        try:
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "run.mcap"
                with path.open("wb") as out:
                    records = (
                        (row, _read_mcap(store, raw, prefix, manifest))
                        for _, row, raw, prefix, manifest in episodes
                    )
                    encode_run(out, records, metadata)
                upload({METADATA: json.dumps(metadata).encode(), path.name: path}, name)
            sent += 1
        except Exception as e:  # noqa: BLE001 - Alloy failures must not stop the next run
            log.warning("Alloy run %s failed: %r", batch_id or rows[0]["id"], e)
            failed += 1
    return sent, failed


def _read_mcap(store, raw: bytes, prefix: str, manifest: dict) -> bytes:
    from botocore.exceptions import ClientError

    try:
        return store.get(prefix + "episode.mcap")
    except FileNotFoundError:
        pass
    except ClientError as e:
        if e.response["Error"]["Code"] not in {"NoSuchKey", "404", "NotFound"}:
            raise
    files = {"episode.json": raw}
    for key in manifest.get("images", ()):
        files[key.removeprefix(prefix)] = store.get(key)
    return episode_mcap(files)


def upload_recording(files: dict[str, bytes | Path], name: str) -> None:
    """Uploads an MCAP and its metadata.json to robot-loop/<name>; a complete earlier upload counts as done."""
    from alloy import storage

    _limit_s3()
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        for file, body in files.items():
            if isinstance(body, Path):
                shutil.copyfile(body, root / file)
            else:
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
            present = stored.intersection(files)
            if not present:
                raise
            for missing in files.keys() - present:
                storage.upload_file(
                    str(root / missing),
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
