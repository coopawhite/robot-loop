"""Antioch scenario runs: running a batch on a session, reading its results, and unpacking its bundles and rows."""

import json
import re
import shutil
import subprocess
import tarfile
from pathlib import Path

ARTIFACT = "bundles.tar.gz"


def download(run_id: str, folder: Path) -> Path:
    archive = folder / ARTIFACT
    folder.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        ["uv", "run", "antioch", "scenario", "download", run_id, "--artifact", ARTIFACT, "--output", str(archive)],
        check=True,
    )
    return archive


def extract(archive: Path, folder: Path) -> Path:
    with tarfile.open(archive) as tar:
        tar.extractall(folder, filter="data")
    return folder


def keep_rows(folder: Path, runs: Path) -> list[Path]:
    kept = []
    for rows in sorted((folder / "runs" / "sim").glob("*.jsonl")):
        runs.mkdir(parents=True, exist_ok=True)
        kept.append(Path(shutil.copy(rows, runs / rows.name)))
    return kept


def batch_command(session: str, policy: str, seed: int, attempts: int, timeout: str = "20m") -> list[str]:
    """One lrmate_batch stack run on a warm session, with no exploration; policy is a synced path or a policy's JSON."""
    row = {"task": "stack", "attempts": attempts, "seed": seed, "explore_mm": 0, "policy": policy}
    return rows_command(session, [row], timeout)


def rows_command(session: str, rows: list[dict], timeout: str = "20m") -> list[str]:
    """One lrmate_batch run per row, queued on a warm session."""
    return [
        "uv", "run", "antioch", "scenario", "run", "lrmate_batch", "--rows", json.dumps(rows[0] if len(rows) == 1 else rows),
        "--timeout", timeout, "--no-stream", "--session", session, "--detach", "--json",
    ]


def run(command: list[str]) -> str:
    """Submits a scenario command and returns its run id."""
    return run_all(command)[0]


def run_all(command: list[str]) -> list[str]:
    """Submits a scenario command and returns its run ids."""
    out = subprocess.run(command, check=True, capture_output=True, text=True).stdout
    ids = re.findall(r'"scenario_run_id":\s*"([0-9a-f]{32})"', out) or re.findall(r"\b[0-9a-f]{32}\b", out)
    if not ids:
        raise RuntimeError(f"no run id in: {out[-500:]}")
    return list(dict.fromkeys(ids))


def record(run_id: str) -> dict:
    """A run's record once it ends: its params, results and outcome."""
    out = subprocess.run(
        ["uv", "run", "antioch", "scenario", "show", run_id, "--follow", "--json"],
        check=True, capture_output=True, text=True,
    ).stdout
    lines = [json.loads(line) for line in out.splitlines() if line.startswith("{")]
    return next(rec for rec in reversed(lines) if "scenario_run_id" in rec)


def results(run_id: str) -> dict:
    """A finished run's results, as the scenario recorded them."""
    return record(run_id).get("results") or {}
