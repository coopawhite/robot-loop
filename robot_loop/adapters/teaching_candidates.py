"""Immutable local teaching candidates and their content-addressed evaluation records."""

import hashlib
import json
import os
import re
import tempfile
from pathlib import Path


def encoded(value):
    return (
        json.dumps(
            value, sort_keys=True, separators=(",", ":"), allow_nan=False
        ).encode()
        + b"\n"
    )


def store(folder, value):
    data = encoded(value)
    digest = hashlib.sha256(data).hexdigest()
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{digest}.json"
    with tempfile.NamedTemporaryFile(dir=folder, delete=False) as tmp:
        temp = Path(tmp.name)
    try:
        temp.write_bytes(data)
        try:
            os.link(temp, path)
        except FileExistsError:
            if path.read_bytes() != data:
                raise ValueError(f"corrupt existing record {path}") from None
    finally:
        temp.unlink()
    return digest


def candidate_dir(root, task):
    if not re.fullmatch(r"[a-z][a-z0-9_-]*", task):
        raise ValueError("invalid task identifier")
    return Path(root) / "candidates" / "teaching" / task


def immutable_state(state):
    return (
        tuple(immutable_state(v) for v in state) if isinstance(state, list) else state
    )


def load_candidate(root, task, revision):
    if not re.fullmatch(r"[0-9a-f]{64}", revision):
        raise ValueError("expected the full candidate SHA-256")
    data = (candidate_dir(root, task) / f"{revision}.json").read_bytes()
    if hashlib.sha256(data).hexdigest() != revision:
        raise ValueError("candidate digest mismatch")
    record = json.loads(data)
    if record["task"] != task or record["format"] != "teaching-q-v1":
        raise ValueError("candidate task or format mismatch")
    values = {
        (immutable_state(state), action): q for state, action, q in record["values"]
    }
    if len(values) != len(record["values"]):
        raise ValueError("duplicate candidate state/action")
    return record, values
