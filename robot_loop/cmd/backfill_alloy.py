"""Pushes the attempts under R2 raw/<source>/ to Alloy, making the MCAP for a bundle that has none.

uv run python -m robot_loop.cmd.backfill_alloy [--source sim] [--since 2026-12-05] [--dry-run]
"""

import argparse
import json
import logging

from robot_loop.adapters.alloy import alloy_bundle, upload_recording
from robot_loop.cmd import wiring
from robot_loop.domain.bundle import episode_mcap

log = logging.getLogger(__name__)


def backfill(store, upload, source: str, since: str = "") -> tuple[int, int]:
    """Uploads each attempt bundle under raw/<source>/ and returns how many it sent and how many failed."""
    prefix = f"raw/{source}/"
    mcaps = set(store.keys(prefix, "episode.mcap"))
    sent = failed = 0
    for key in store.keys(prefix, "manifest.json"):
        date, episode_id = key.split("/")[2:4]
        if "/labels/" in key or (since and date < since):
            continue
        bundle = key.rsplit("/", 1)[0] + "/"
        try:
            files = {"episode.json": store.get(bundle + "episode.json")}
            if bundle + "episode.mcap" in mcaps:
                files["episode.mcap"] = store.get(bundle + "episode.mcap")
            else:
                for image in json.loads(store.get(key)).get("images", []):
                    files[image.removeprefix(bundle)] = store.get(image)
            named = {
                bundle + "episode.json": files["episode.json"],
                bundle + "episode.mcap": episode_mcap(files),
            }
            upload(alloy_bundle(named, key), episode_id)
            sent += 1
        except Exception as e:  # noqa: BLE001 - one failed bundle must not stop the rest
            log.warning("%s failed: %r", bundle, e)
            failed += 1
    return sent, failed


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="sim")
    ap.add_argument("--since", default="", help="only bundles on or after this date")
    ap.add_argument(
        "--dry-run", action="store_true", help="build every recording and upload none"
    )
    a = ap.parse_args()
    store = wiring.r2()
    if a.dry_run:
        sent, failed = backfill(store, lambda files, name: None, a.source, a.since)
        print(f"would send {sent} recordings to Alloy, {failed} failed")
    else:
        sent, failed = backfill(store, upload_recording, a.source, a.since)
        print(f"sent {sent} recordings to Alloy, {failed} failed")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
