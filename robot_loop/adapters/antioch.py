"""Antioch scenario runs: downloading a batch's archive and unpacking its bundles and rows."""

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
