"""Antioch scenario runs: downloading a batch's archive and unpacking its bundles and rows."""

import shutil
import subprocess
import tarfile
from pathlib import Path

from robot_loop.adapters.local import bundle_files, upload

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
    for root in bundle_roots(folder):
        group = root.relative_to(folder)
        for rows in sorted((root / "runs" / "sim").glob("*.jsonl")):
            target = runs / group / rows.name
            target.parent.mkdir(parents=True, exist_ok=True)
            kept.append(Path(shutil.copy(rows, target)))
    return kept


def bundle_roots(folder: Path) -> list[Path]:
    """The batch root or each policy root in an evaluation archive; empty archives are errors."""
    roots = [root for root in [folder, *sorted(folder.iterdir())]
             if root.is_dir() and bundle_files(root / "telemetry")]
    if not roots:
        raise ValueError("archive contains no telemetry bundles")
    return roots


def upload_bundles(folder: Path, sink) -> tuple[int, int]:
    """Uploads batch or multi-policy telemetry with bucket-relative keys."""
    sent = failed = 0
    for root in bundle_roots(folder):
        ok, errors = upload(root / "telemetry", sink)
        sent += ok
        failed += errors
    return sent, failed
