"""Turns Alastair's kit folders (run logs, capture sessions, read-outs, #37 step folders) into one session MCAP.

uv run python -m robot_loop.cmd.import_kit FOLDER... [--attach FILE] [--upload]
"""

import argparse
import itertools
import json
import os
import subprocess
from pathlib import Path

from robot_loop.adapters import kit as kit_files
from robot_loop.domain import kit
from robot_loop.domain.mcap_episode import (
    calibration,
    camera_frames,
    encode_session,
    topics,
)

BLOCKS = Path("vendor/lr_mate_starter/cell_model/blocks/blocks.json")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folders", nargs="+", type=Path, help="kit run, capture session, read-out or step folders")
    ap.add_argument("--cameras", type=Path, default=Path("calibration/cameras"))
    ap.add_argument("--out", type=Path, default=Path("outputs/sessions"))
    ap.add_argument("--attach", type=Path, action="append", default=[], help="another file, such as the TOUCH2 listing")
    ap.add_argument("--upload", action="store_true", help="put it in R2, and in Alloy when ALLOY_API_KEY is set")
    a = ap.parse_args()

    messages, frames, attachments = [], [], {}
    for folder in a.folders:
        m, f, files = kit_files.read(folder)
        messages, frames, attachments = messages + m, frames + f, attachments | files
    if not messages:
        raise SystemExit("nothing the kit recorded was found in " + ", ".join(map(str, a.folders)))
    messages = kit.one_label_per_shot(messages)
    start, end = min(t for _, t, _ in messages), max(t for _, t, _ in messages)
    setups = kit_files.cameras(a.cameras)
    messages += [(f"/camera/{c.name}/calibration", start, calibration(c, start)) for c in setups]
    messages += [("/tf", t, frames) for t, frames in camera_frames(setups, start, end)]
    commit = subprocess.run(["git", "rev-parse", "HEAD"], check=True, capture_output=True, text=True).stdout.strip()
    attachments |= {"robot.json": Path("calibration/robot.json").read_bytes(), "blocks.json": BLOCKS.read_bytes(),
                    "commit.txt": commit.encode()}
    attachments |= {f"cameras/{p.name}": p.read_bytes() for p in sorted(a.cameras.glob("*.json"))}
    attachments |= {p.name: p.read_bytes() for p in a.attach}

    key = kit.session_key(start)
    session = key.split("/")[-2]
    meta = {"recording": "session", "session_id": f"{key.split('/')[2]}-{session}", "source": "robot", "started_at": kit.iso(start),
            "ended_at": kit.iso(end), "inputs": ", ".join(f.name for f in a.folders), "robot_loop_commit": commit}
    path = a.out / f"{meta['session_id']}.mcap"
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as out:
        encode_session(out, itertools.chain(sorted(messages, key=lambda m: m[1]), *frames), attachments, meta)
    data = path.read_bytes()
    counts = topics(data)
    for topic, n in sorted(counts.items()):
        print(f"{topic:32} {n}")
    print(f"wrote {path} ({len(data) / 1e6:.1f} MB, {len(attachments)} attachments)")
    print("not recorded by the kit: " + (", ".join(kit.missing_topics(set(counts))) or "nothing"))
    if a.upload:
        upload(key, data, meta | {"topics": json.dumps(counts)})


def upload(key: str, data: bytes, meta: dict, store=None, alloy=None) -> None:
    """Puts the recording and its metadata.json in the store, then in Alloy, writing only what is missing.

    An existing session.mcap must hold the same bytes, so a failed upload can run again; nothing is overwritten."""
    from robot_loop.cmd import wiring

    store = store or wiring.r2()
    folder = key.rsplit("/", 1)[0] + "/"
    if store.keys(folder, "session.mcap"):
        if store.get(key) != data:
            raise SystemExit(f"{key} already holds a different recording; it is never overwritten")
    else:
        store.put(key, data, "application/octet-stream")
    if store.keys(folder, "metadata.json"):
        sidecar = store.get(folder + "metadata.json")
    else:
        sidecar = json.dumps(meta, indent=1).encode()
        store.put(folder + "metadata.json", sidecar, "application/json")
    print(f"uploaded {key}")
    if alloy is None and os.environ.get("ALLOY_API_KEY"):
        from robot_loop.adapters.alloy import upload_recording as alloy
    if alloy is not None:
        alloy({"session.mcap": data, "metadata.json": sidecar}, meta["session_id"])
        print(f"uploaded to Alloy at robot-loop/{meta['session_id']}")


if __name__ == "__main__":
    main()
