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
from hashlib import file_digest, sha256
from pathlib import Path

from robot_loop.domain.bundle import episode_mcap
from robot_loop.domain.mcap_episode import encode_run, ns

TIMEOUT = 10
METADATA = "metadata.json"


log = logging.getLogger(__name__)


RUNS = "runs/"
SEAL = "run.json"


def seal_run(store, source: str, batch_id: str, attempts) -> str:
    """Persists the expected attempts after a run has stopped."""
    keys = sorted(set(attempts))
    if not keys:
        raise ValueError("cannot seal a run with no attempts")
    if source not in {"robot", "sim", "fake"}:
        raise ValueError(f"unknown run source: {source}")
    identity = (source, batch_id, "" if batch_id else keys[0])
    name = "run-" + sha256(json.dumps(identity).encode()).hexdigest()[:24]
    key = f"{RUNS}{source}/{name}/{SEAL}"
    seal = json.dumps({"source": source, "batch_id": batch_id, "attempts": keys}, sort_keys=True).encode()
    save_seal(store, key, seal)
    return key


def save_seal(store, key: str, seal: bytes) -> None:
    try:
        existing = _get_or_missing(store, key)
    except FileNotFoundError:
        store.put(key, seal, "application/json")
    else:
        if existing != seal:
            raise ValueError(f"existing run inventory differs at {key}")


def seal_archive(store, manifests) -> list[str]:
    """Seals runs from an archive known to contain their complete attempts."""
    groups = defaultdict(list)
    for key in manifests:
        if "/labels/" in key:
            continue
        row = _read_row(store, key)[0]
        batch_id = row.get("batch_id") or ""
        groups[(row["source"], batch_id, "" if batch_id else key)].append(key)
    return [seal_run(store, source, batch_id, keys) for (source, batch_id, _), keys in groups.items()]


def publish_runs(store, seals, upload, since: str = "") -> tuple[int, int]:
    """Publishes sealed runs only when all their expected attempts can be read."""
    sent = failed = 0
    for key in sorted(set(seals)):
        try:
            seal = json.loads(store.get(key))
            attempts = seal["attempts"]
            if not attempts or any("/labels/" in a or not a.startswith(f"raw/{seal['source']}/") for a in attempts):
                raise ValueError("invalid run inventory")
            if since and all(a.split("/")[2] < since for a in attempts):
                continue
            episodes = sorted((_read_row(store, a) for a in attempts), key=lambda e: (ns(e[0]["time"]), e[0]["id"]))
            rows = [row for row, *_ in episodes]
            if any((r["source"], r.get("batch_id") or "") != (seal["source"], seal["batch_id"]) for r in rows):
                raise ValueError("attempt belongs to a different run")
            if len({r["id"] for r in rows}) != len(rows):
                raise ValueError("duplicate episode in run inventory")
            metadata = {
                "recording": "run", "source": seal["source"], "batch_id": seal["batch_id"],
                "started_at": rows[0]["time"],
                "ended_at": max((r.get("ended_at") or r["time"] for r in rows), key=ns),
                "attempts": len(rows),
                "failed_attempts": sum(r["outcome"] != "placed" for r in rows),
            }
            for field in ("task", "policy_version"):
                values = {r[field] for r in rows if field in r}
                if len(values) == 1:
                    metadata[field] = values.pop()
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "run.mcap"
                with path.open("wb") as out:
                    records = (
                        (row, _read_mcap(store, raw, prefix, manifest))
                        for row, raw, prefix, manifest in episodes
                    )
                    encode_run(out, records, metadata)
                upload({METADATA: json.dumps(metadata).encode(), path.name: path}, Path(key).parent.name)
            sent += 1
        except Exception as e:  # noqa: BLE001 - Alloy failures must not stop the next run
            log.warning("Alloy run %s failed: %r", key, e)
            failed += 1
    return sent, failed


def _read_row(store, key):
    manifest = json.loads(store.get(key))
    prefix = key.rsplit("/", 1)[0] + "/"
    raw = store.get(prefix + "episode.json")
    row = json.loads(raw)
    if manifest.get("episode_id", row["id"]) != row["id"]:
        raise ValueError("episode manifest and row disagree")
    return row, raw, prefix, manifest


def _get_or_missing(store, key: str) -> bytes:
    from botocore.exceptions import ClientError

    try:
        return store.get(key)
    except ClientError as e:
        if e.response["Error"]["Code"] not in {"NoSuchKey", "404", "NotFound"}:
            raise
        raise FileNotFoundError(key) from e


def _read_mcap(store, raw: bytes, prefix: str, manifest: dict) -> bytes:
    try:
        return _get_or_missing(store, prefix + "episode.mcap")
    except FileNotFoundError:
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
            present = stored.keys() & files.keys()
            if not present:
                raise
            if "run.mcap" in files:
                for present_file in present:
                    _verify_stored(storage, stored[present_file], root / present_file, base_url)
            for missing in sorted(files.keys() - present):
                storage.upload_file(
                    str(root / missing),
                    path=path,
                    base_url=base_url,
                    overwrite=False,
                    timeout=TIMEOUT,
                )


def _stored(storage, path: str, base_url: str) -> dict[str, str]:
    """The file names this path already holds."""
    found, token = {}, None
    while True:
        page = storage.list_files(
            path=path,
            base_url=base_url,
            recursive=True,
            continuation_token=token,
            timeout=TIMEOUT,
        )
        found.update((Path(item.key).name, item.key) for item in page)
        token = page.next_token
        if not token:
            return found


def _verify_stored(storage, key: str, expected: Path, base_url: str) -> None:
    with tempfile.TemporaryDirectory() as folder:
        saved = Path(folder) / expected.name
        storage.download_file(key, saved, base_url=base_url, timeout=TIMEOUT)
        with saved.open("rb") as actual, expected.open("rb") as wanted:
            if file_digest(actual, "sha256").digest() != file_digest(wanted, "sha256").digest():
                raise ValueError(f"existing Alloy recording differs at {key}")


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
