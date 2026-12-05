"""Files on this machine: a folder laid out like the bucket, episode rows as JSON lines, policy files and saved bundles."""

import logging
from pathlib import Path

from robot_loop.domain import log
from robot_loop.domain.model import Episode
from robot_loop.domain.policy import Policy, from_json, to_json

logger = logging.getLogger(__name__)
TYPES = {".json": "application/json", ".jpg": "image/jpeg"}


class Folder:
    """A telemetry sink and bundle store that keeps the bucket's keys as paths under root."""

    def __init__(self, root="outputs/telemetry"):
        self.root = Path(root)

    def put(self, key, body, content_type):
        path = self.root / key
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(body)

    def get(self, key: str) -> bytes:
        return (self.root / key).read_bytes()

    def keys(self, prefix: str, name: str) -> list[str]:
        base = self.root / prefix
        return sorted(str(p.relative_to(self.root)) for p in base.rglob(name)) if base.exists() else []


def append_rows(path, episodes: list[Episode]) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a") as f:
        for ep in episodes:
            f.write(log.to_line(ep) + "\n")


def read_rows(folder) -> list[Episode]:
    return [log.from_line(line) for p in sorted(Path(folder).rglob("*.jsonl")) for line in p.read_text().splitlines() if line]


def load_policy(path) -> Policy:
    return from_json(Path(path).read_text())


def latest_policy(folder) -> Path:
    files = sorted(Path(folder).glob("v*.json"), key=lambda p: int(p.stem[1:]))
    if not files:
        raise FileNotFoundError(f"no policy files in {folder}")
    return files[-1]


def save_policy(folder, policy: Policy) -> Path:
    path = Path(folder) / f"v{policy.version}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(to_json(policy))
    return path


def bundle_files(root: Path) -> list[list[Path]]:
    """Every bundle under root as its files, the manifest last."""
    bundles = []
    for manifest in sorted(Path(root).rglob("manifest.json")):
        files = sorted(p for p in manifest.parent.rglob("*") if p.is_file() and p != manifest)
        bundles.append([*files, manifest])
    return bundles


def upload(root: Path, sink) -> tuple[int, int]:
    """Sends every bundle under root to the sink, keyed by its path below root, and returns how many it sent and how many failed."""
    sent = failed = 0
    for files in bundle_files(root):
        try:
            for f in files:
                sink.put(f.relative_to(root).as_posix(), f.read_bytes(), TYPES.get(f.suffix, "application/octet-stream"))
            sent += 1
        except Exception as e:  # noqa: BLE001 - one failed bundle must not stop the rest
            logger.warning("%s failed: %r", files[-1].parent, e)
            failed += 1
    return sent, failed
