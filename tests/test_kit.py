import csv
import io
import json
from pathlib import Path

import cv2
import numpy as np
import pytest
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

from robot_loop.adapters import kit as kit_files
from robot_loop.adapters.local import Folder
from robot_loop.cmd.import_kit import upload
from robot_loop.domain.mcap_episode import calibration, camera_frames, encode_session

FIXTURES = Path(__file__).parent / "fixtures/kit"
T = 1796440000.0


def capture_session(folder: Path) -> Path:
    """A capture session as the kit's capture/ writes it: three video frames, a still, polls and notes."""
    (folder / "video").mkdir(parents=True)
    (folder / "stills/A").mkdir(parents=True)
    video = cv2.VideoWriter(str(folder / "video/A_000.avi"), cv2.VideoWriter_fourcc(*"MJPG"), 10, (32, 18))
    for i in range(3):
        video.write(np.full((18, 32, 3), 60 * i, np.uint8))
    video.release()
    cv2.imwrite(str(folder / "stills/A/000003_130000.jpg"), np.zeros((36, 64, 3), np.uint8))
    with (folder / "index_A.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["n", "role", "t_mono", "t_wall", "wall_iso", "grab_n", "video_file", "video_frame",
                    "still_file", "snap_file", "dropped_total", "queue_len"])
        for i in range(3):
            w.writerow([i, "A", 10 + i / 10, T + i / 10, "", i, "video/A_000.avi", i, "", "", 0, 0])
        w.writerow([3, "A", 10.3, T + 0.3, "", 3, "", "", "stills/A/000003_130000.jpg", "", 1, 0])
    polls = [{"t_wall": T, "ok": True, "pose": [1, 2, 3, 180, 0, 39], "regs": {"10": 1}},
             {"t_wall": T + 0.5, "ok": False, "err": "timeout"}]
    (folder / "robot.jsonl").write_text("".join(json.dumps(p) + "\n" for p in polls))
    (folder / "events.jsonl").write_text(json.dumps({"t_wall": T, "kind": "start"}) + "\n")
    (folder / "manifest.json").write_text(json.dumps({"session": "s", "started": "2026-12-05T13:00:00"}))
    (folder / "NOTES.txt").write_text("four bricks stacked at the centre\n")
    return folder


def test_kit_folders_become_one_session_recording_with_the_61_topics(tmp_path):
    messages, frames, attachments = [], [], {}
    for folder in (FIXTURES / "run", FIXTURES / "from_robot", FIXTURES / "shuffle_02", capture_session(tmp_path / "s")):
        m, f, a = kit_files.read(folder)
        messages, frames, attachments = messages + m, frames + f, attachments | a
    [camera] = [c for c in kit_files.cameras(Path(__file__).parents[1] / "calibration/cameras") if c.name == "cam_a"]
    start, end = min(t for _, t, _ in messages), max(t for _, t, _ in messages)
    messages.append(("/camera/cam_a/calibration", start, calibration(camera, start)))
    messages += [("/tf", t, frames) for t, frames in camera_frames([camera], start, end)]
    out = io.BytesIO()
    stream = sorted(messages, key=lambda m: m[1]) + [m for f in frames for m in f]
    encode_session(out, stream, attachments, {"session_id": "test"})

    reader = make_reader(io.BytesIO(out.getvalue()), decoder_factories=[DecoderFactory()])
    summary = reader.get_summary()
    schemas = {c.topic: summary.schemas[c.schema_id].name for c in summary.channels.values()}
    counts = {c.topic: summary.statistics.channel_message_counts[c.id] for c in summary.channels.values()}
    assert schemas == {
        "/kit/log": "robot_loop.KitEvent", "/arm/registers": "robot_loop.Registers",
        "/arm/tool_pose": "foxglove.PoseInFrame", "/arm/joints": "sensor_msgs/msg/JointState",
        "/arm/io": "robot_loop.Io", "/moves": "robot_loop.Move", "/servo": "robot_loop.ServoEvent",
        "/label": "robot_loop.StepLabel", "/camera/cam_a": "foxglove.CompressedImage",
        "/camera/cam_b": "foxglove.CompressedImage", "/camera/cam_a/calibration": "foxglove.CameraCalibration",
        "/frame_timing": "robot_loop.FrameTiming", "/operator": "robot_loop.OperatorNote",
        "/tf": "foxglove.FrameTransforms",
    }
    assert (counts["/moves"], counts["/arm/io"], counts["/camera/cam_a"], counts["/frame_timing"]) == (11, 2, 5, 4)
    joints = [m.position for _, _, _, m in reader.iter_decoded_messages(topics=["/arm/joints"])]
    assert len(joints) == 1 and len(joints[0]) == 6
    names = {a.name for a in make_reader(io.BytesIO(out.getvalue())).iter_attachments()}
    assert {"run/log.jsonl", "run/plan.json", "shuffle_02/positions.json", "s/NOTES.txt"} <= names


KEY = "raw/robot/2026-12-05/session-130846/session.mcap"
SIDECAR = KEY.replace("session.mcap", "metadata.json")
META = {"session_id": "2026-12-05-session-130846"}


class Flaky(Folder):
    """A local store whose put fails once for keys ending in one name."""

    def __init__(self, root, fail):
        super().__init__(root)
        self.fail = fail

    def put(self, key, body, content_type):
        if self.fail and key.endswith(self.fail):
            self.fail = None
            raise OSError("network down")
        super().put(key, body, content_type)


def test_an_upload_that_failed_at_the_metadata_resumes_and_keeps_the_recording(tmp_path):
    store, sent = Flaky(tmp_path, "metadata.json"), []
    with pytest.raises(OSError):
        upload(KEY, b"mcap", META, store, lambda files, name: sent.append(files))
    assert not sent
    upload(KEY, b"mcap", META, store, lambda files, name: sent.append(files))
    assert store.get(KEY) == b"mcap" and json.loads(store.get(SIDECAR)) == META
    assert sent == [{"session.mcap": b"mcap", "metadata.json": store.get(SIDECAR)}]


def test_an_upload_that_failed_at_alloy_sends_to_alloy_again(tmp_path):
    sent = []

    def alloy(files, name):
        sent.append(name)
        if len(sent) == 1:
            raise OSError("alloy down")

    with pytest.raises(OSError):
        upload(KEY, b"mcap", META, Folder(tmp_path), alloy)
    upload(KEY, b"mcap", META, Folder(tmp_path), alloy)
    assert sent == [META["session_id"]] * 2


def test_an_upload_never_overwrites_a_different_recording(tmp_path):
    store, sent = Folder(tmp_path), []
    upload(KEY, b"mcap", META, store, lambda files, name: None)
    with pytest.raises(SystemExit):
        upload(KEY, b"other", META, store, lambda files, name: sent.append(name))
    assert store.get(KEY) == b"mcap" and not sent
