"""Reads Alastair's kit folders from disk: `realarm` run logs, capture sessions, robot read-outs and #37 step folders.

`read` returns the session's messages (frames lazily, decoded from the capture video with OpenCV) and the other files."""

import csv
import json
from collections.abc import Iterator
from pathlib import Path

from robot_loop.domain import kit
from robot_loop.domain.camera import CameraSetup, from_dict

KEEP = {".json", ".jsonl", ".md", ".txt", ".ls", ".csv"}


def _jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def _is_run_log(path: Path) -> bool:
    first = path.read_text().split("\n", 1)[0]
    return '"kind"' in first and '"wall"' in first and '"t"' in first


def _start(log: Path, lines: list[dict]) -> int:
    """The run's start from the kit's own log.mcap beside it, which stamps each line in nanoseconds."""
    beside = log.with_suffix(".mcap")
    if not beside.exists():
        return kit.run_start(lines)
    from mcap.reader import make_reader

    with beside.open("rb") as f:
        _, _, first = next(make_reader(f).iter_messages(log_time_order=True))
    return first.log_time - round(json.loads(first.data)["t"] * 10**9)


def _frames(session: Path, role: str, rows: list[dict]) -> Iterator[kit.Message]:
    import cv2

    camera, video, n = f"cam_{role.lower()}", None, 0
    for row in rows:
        if row.get("still_file"):
            yield from kit.frame_messages(camera, row, (session / row["still_file"]).read_bytes(), "still")
            continue
        if not row.get("video_file"):
            continue
        if video is None or video[0] != row["video_file"]:
            video, n = (row["video_file"], cv2.VideoCapture(str(session / row["video_file"]))), 0
        while n <= int(row["video_frame"]):
            ok, image = video[1].read()
            n += 1
        if ok:
            yield from kit.frame_messages(camera, row, cv2.imencode(".jpg", image)[1].tobytes(), "video")


def read(folder: Path) -> tuple[list[kit.Message], list[Iterator[kit.Message]], dict[str, bytes]]:
    """A folder's messages, its camera frames as lazy streams, and its other files to attach by their paths."""
    messages, frames, attachments, used = [], [], {}, set()
    for path in sorted(folder.rglob("*")):
        if path.name == "positions.json" and "shot" in (p := json.loads(path.read_text())):
            images = {f.stem: f.read_bytes() for f in path.parent.glob("cam_*.jpg")}
            messages += kit.step_messages(p, images)
        elif path.suffix == ".jsonl" and path.name not in ("robot.jsonl", "events.jsonl") and _is_run_log(path):
            lines = _jsonl(path)
            messages += kit.run_messages(lines, _start(path, lines))
        elif path.name.startswith("robot_readout") and path.suffix == ".txt":
            messages += kit.readout_messages(path.read_text())
        elif path.name == "robot.jsonl":
            messages += kit.poll_messages(_jsonl(path))
            used.add(path)
        elif path.name.endswith("records.jsonl"):
            messages += kit.shuffle_messages(_jsonl(path))
        elif path.name == "events.jsonl":
            messages += [("/kit/log", round(e["t_wall"] * 10**9), e) for e in _jsonl(path)]
        elif path.name.startswith("index_") and path.suffix == ".csv":
            rows = list(csv.DictReader(path.open()))
            if rows:
                frames.append(_frames(path.parent, path.stem.removeprefix("index_"), rows))
                messages.append(("/kit/log", round(float(rows[0]["t_wall"]) * 10**9),
                                 {"kind": "capture_index", "file": path.name, "frames": len(rows)}))
            used.add(path)
        elif path.name == "NOTES.txt":
            start = json.loads((path.parent / "manifest.json").read_text()).get("started", "")
            messages += kit.operator_messages(path.read_text(), kit.local_ns(start.replace("T", " ")[:19]))
        if path.is_file() and path.suffix.lower() in KEEP and path not in used:
            attachments[f"{folder.name}/{path.relative_to(folder).as_posix()}"] = path.read_bytes()
    return messages, frames, attachments


def cameras(folder: Path) -> list[CameraSetup]:
    """The camera calibration files in a folder such as calibration/cameras/."""
    return [from_dict(json.loads(p.read_text())) for p in sorted(folder.glob("*.json"))]
