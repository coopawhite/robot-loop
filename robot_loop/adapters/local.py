"""Files on this machine: a folder laid out like the bucket, episode rows as JSON lines, policy files and saved bundles."""

import json
import logging
from pathlib import Path

from robot_loop.domain import log
from robot_loop.domain.model import Episode, Review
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
        return sorted(p.relative_to(self.root).as_posix() for p in base.rglob(name)) if base.exists() else []


def append_rows(path, episodes: list[Episode]) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a") as f:
        for ep in episodes:
            f.write(log.to_line(ep) + "\n")


def read_rows(folder) -> list[Episode]:
    return [log.from_line(line) for p in sorted(Path(folder).rglob("*.jsonl")) for line in p.read_text().splitlines() if line]


class RowReader:
    """Attempts from the dated rows files a run keeps in a folder, such as `runs/robot/2026-12-05.jsonl`.

    The last row of an attempt wins, and other JSON-lines files, such as `interrupted.jsonl`, are left out."""

    def __init__(self, folder="runs/robot"):
        self.folder = Path(folder)

    def episodes(self, since=None, sources=(), episode_id=None) -> list[Episode]:
        lines = [line for p in sorted(self.folder.glob("*-*-*.jsonl")) for line in p.read_text().splitlines() if line]
        rows = {ep.id: ep for ep in map(log.from_line, lines)}
        return [
            ep
            for ep in rows.values()
            if (not since or ep.time >= since)
            and (not sources or ep.source in sources)
            and (not episode_id or ep.id == episode_id)
        ]

    def reviews(self, since=None) -> list[Review]:
        return []


def is_network(path) -> bool:
    return bool(json.loads(Path(path).read_text()).get("network"))


def load_policy(path) -> Policy:
    """A policy file, or the network it names under `network`, which answers the same calls."""
    if is_network(path):
        from robot_loop.adapters import net_policy

        return net_policy.load(path)
    return from_json(Path(path).read_text())


def policy_files(folder) -> list[Path]:
    return sorted(Path(folder).glob("v*.json"), key=lambda p: int(p.stem[1:]))


def latest_policy(folder) -> Path:
    """The highest version of the table policies in folder, leaving out network policies."""
    files = [p for p in policy_files(folder) if not is_network(p)]
    if not files:
        raise FileNotFoundError(f"no policy files in {folder}")
    return files[-1]


def latest_network(folder) -> Path | None:
    """The highest version of the network policies in folder, or None when it has none."""
    files = [p for p in policy_files(folder) if is_network(p)]
    return files[-1] if files else None


def next_version(folder) -> int:
    """One more than the highest version of any policy in folder."""
    return max((int(p.stem[1:]) for p in policy_files(folder)), default=-1) + 1


def save_policy(folder, policy: Policy) -> Path:
    path = Path(folder) / f"v{policy.version}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(to_json(policy))
    return path


def bundle_files(root: Path) -> list[list[Path]]:
    """Every bundle under root as its files, the manifest last; a label bundle inside an attempt's folder is its own bundle."""
    bundles = []
    for manifest in sorted(Path(root).rglob("manifest.json")):
        files = sorted(p for p in manifest.parent.rglob("*") if p.is_file() and p != manifest and _owner(p) == manifest)
        bundles.append([*files, manifest])
    return bundles


def _owner(path: Path) -> Path:
    """The manifest of the nearest folder above path that has one."""
    return next(d / "manifest.json" for d in path.parents if (d / "manifest.json").exists())


def upload(root: Path, sink, done=frozenset()) -> tuple[int, int]:
    """Sends every bundle under root whose manifest key is not in done to the sink, keyed by its path below root.

    Returns how many it sent and how many failed."""
    sent = failed = 0
    for files in bundle_files(root):
        if files[-1].relative_to(root).as_posix() in done:
            continue
        try:
            for f in files:
                sink.put(f.relative_to(root).as_posix(), f.read_bytes(), TYPES.get(f.suffix, "application/octet-stream"))
            sent += 1
        except Exception as e:  # noqa: BLE001 - one failed bundle must not stop the rest
            logger.warning("%s failed: %r", files[-1].parent, e)
            failed += 1
    return sent, failed
