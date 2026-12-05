"""Shared wiring for the commands: secrets, the reader named by --from, and the sinks."""

import os
import shutil
import subprocess
from pathlib import Path

READERS = ("basin", "r2", "local")
# fnox.toml holds these. A .env file may fill gaps. Neither overrides the environment.
SECRETS = (
    "R2_ACCOUNT_ID",
    "R2_ACCESS_KEY_ID",
    "R2_SECRET_ACCESS_KEY",
    "R2_BUCKET",
    "WRANGLER_BASIN_SQL_AUTH_TOKEN",
    "ALLOY_API_KEY",
)


def load_env(path=".env") -> None:
    """Fills missing secrets from a KEY=VALUE file, then from fnox."""
    _load_file(path)
    missing = [key for key in SECRETS if not os.environ.get(key)]
    if missing:
        _load_fnox(missing)


def _load_file(path) -> None:
    p = Path(path)
    if not p.exists():
        return
    for line in p.read_text().splitlines():
        k, sep, v = line.partition("=")
        if sep and not line.lstrip().startswith("#"):
            os.environ.setdefault(k.strip(), v.strip().strip("'\""))


def _load_fnox(missing: list[str]) -> None:
    fnox = shutil.which("fnox")
    if not fnox:
        return
    for key in missing:
        try:
            result = subprocess.run(
                [fnox, "get", key], check=True, capture_output=True, text=True
            )
        except (OSError, subprocess.CalledProcessError):
            continue
        # fnox get prints the secret plus a trailing newline.
        value = result.stdout.removesuffix("\n")
        if value:
            os.environ.setdefault(key, value)


def open_reader(kind: str, root: str = "outputs/telemetry"):
    load_env()
    if kind == "basin":
        from robot_loop.adapters.basin import BasinReader

        return BasinReader()
    from robot_loop.adapters.bundles import BundleReader

    return BundleReader(r2() if kind == "r2" else local(root))


def r2():
    from robot_loop.adapters.r2 import R2

    load_env()
    return R2()


def alloy_enabled() -> bool:
    return bool(os.environ.get("ALLOY_API_KEY"))


def publish_alloy(folder, episodes=None) -> tuple[int, int]:
    from robot_loop.adapters.alloy import publish_runs, upload_recording
    from robot_loop.domain.bundle import prefix

    if not alloy_enabled():
        return 0, 0
    keys = folder.keys("raw", "manifest.json")
    if episodes is not None:
        expected = {prefix(ep) + "manifest.json" for ep in episodes}
        if missing := expected.difference(keys):
            print(f"Alloy skipped the run: {len(missing)} attempt bundles are missing locally.")
            return 0, 1
        keys = expected
    sent, failed = publish_runs(folder, keys, upload_recording)
    print(f"Alloy: {sent} runs delivered, {failed} failed.")
    return sent, failed


def local(root):
    from robot_loop.adapters.local import Folder

    return Folder(root)
