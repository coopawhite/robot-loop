"""An attempt, or a whole session on the arm, as an MCAP recording.

Pictures, calibration, poses and joints use the open Foxglove and ROS 2 schemas; the rest use robot_loop schemas."""

import base64
import io
import json
import math
from dataclasses import asdict
from datetime import datetime

from robot_loop.domain.camera import CameraSetup, axes, to_dict
from robot_loop.domain.labels import first_label
from robot_loop.domain.model import Episode

NUM, STR = {"type": "number"}, {"type": "string"}
BLOCK = {"type": "object", "properties": {k: STR for k in ("colour", "kind")} | {k: NUM for k in ("x", "y", "angle", "top")}}
SCHEMAS = {
    "/episode": {
        "title": "robot_loop.Episode",
        "type": "object",
        "properties": {
            "episode_id": STR, "batch_id": STR, "source": STR, "policy_version": {"type": "integer"},
            "task": STR, "level": {"type": "integer"}, "stack_id": STR,
            "block": BLOCK,
            "target": {"type": "object", "properties": {k: NUM for k in ("x", "y", "angle", "surface")}},
            "correction": {"type": "object", "properties": {k: NUM for k in ("dx", "dy", "angle", "press")}},
            "place": {"type": "object", "properties": {k: NUM for k in ("dx", "dy", "angle", "press")}},
            "truth": {"type": ["object", "null"]},
        },
    },
    "/moves": {
        "title": "robot_loop.Move",
        "type": "object",
        "properties": {
            "index": {"type": "integer"},
            "to": {"type": "array", "items": NUM, "description": "x, y, height, cup, angle"},
            "answer": STR, "sent_at": STR, "done_at": STR, "label": STR, "err_mm": NUM,
            "phase": {**STR, "description": "not accepted, running, completed or faulted"},
            "state": {"type": "object", "description": "what the arm reported after the move: tool, joints, holding"},
        },
    },
    "/seen": {"title": "robot_loop.Seen", "type": "object", "properties": {"blocks": {"type": "array", "items": BLOCK}}},
    "/label": {
        "title": "robot_loop.Label",
        "type": "object",
        "properties": {k: STR for k in ("episode_id", "outcome", "cause", "labelled_by", "labelled_at", "note")},
    },
}
POSE = {
    "title": "foxglove.PoseInFrame",
    "type": "object",
    "properties": {
        "timestamp": {"type": "object", "properties": {"sec": {"type": "integer"}, "nsec": {"type": "integer"}}},
        "frame_id": STR,
        "pose": {
            "type": "object",
            "properties": {
                "position": {"type": "object", "properties": {k: NUM for k in "xyz"}},
                "orientation": {"type": "object", "properties": {k: NUM for k in "xyzw"}},
            },
        },
    },
}
JOINT_STATE = "sensor_msgs/msg/JointState"
JOINT_STATE_MSGDEF = """std_msgs/Header header
string[] name
float64[] position
float64[] velocity
float64[] effort
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
"""
IMAGE = {
    "title": "foxglove.CompressedImage",
    "type": "object",
    "properties": {
        "timestamp": {"type": "object", "properties": {"sec": {"type": "integer"}, "nsec": {"type": "integer"}}},
        "frame_id": STR,
        "data": {"type": "string", "contentEncoding": "base64"},
        "format": STR,
    },
}

CALIBRATION = {
    "title": "foxglove.CameraCalibration",
    "type": "object",
    "properties": {
        "timestamp": {"type": "object", "properties": {"sec": {"type": "integer"}, "nsec": {"type": "integer"}}},
        "frame_id": STR, "width": {"type": "integer"}, "height": {"type": "integer"}, "distortion_model": STR,
        "D": {"type": "array", "items": NUM}, "K": {"type": "array", "items": NUM},
        "R": {"type": "array", "items": NUM}, "P": {"type": "array", "items": NUM},
        "pose": {"type": "object", "description": "the camera's place in WORLD millimetres from its calibration file"},
        "fps": {"type": "number", "description": "the frame rate the webcam granted in this run"},
    },
}
XYZ = {"type": "object", "properties": {k: NUM for k in "xyz"}}
XYZW = {"type": "object", "properties": {k: NUM for k in "xyzw"}}
TRANSFORMS = {
    "title": "foxglove.FrameTransforms",
    "type": "object",
    "properties": {"transforms": {"type": "array", "items": {"type": "object", "properties": {
        "timestamp": {"type": "object", "properties": {"sec": {"type": "integer"}, "nsec": {"type": "integer"}}},
        "parent_frame_id": STR, "child_frame_id": STR, "translation": XYZ, "rotation": XYZW,
    }}}},
}
TOOL_FRAME = "tool"
SECOND = 10**9
EVENT = {"type": "object", "description": "one line of the kit's log, as written"}
SESSION_SCHEMAS = {
    "/moves": SCHEMAS["/moves"],
    "/label": {
        "title": "robot_loop.StepLabel",
        "type": "object",
        "properties": {"shot": STR, "arm": STR, "bricks": {"type": "array", "description": "the commanded poses"},
                       "step": {"type": "integer"}, "plan": STR, "run_exit": {"type": ["integer", "null"]},
                       "from": {"type": ["object", "null"]}, "note": STR},
    },
    "/arm/registers": {
        "title": "robot_loop.Registers",
        "type": "object",
        "properties": {"kind": {"enum": ["write", "readback", "poll", "readout"]}, "step": {"type": ["integer", "null"]},
                       "registers": {"type": "object", "description": "R<n> values and PR<n> as X, Y, Z, W, P, R"}},
    },
    "/arm/io": {"title": "robot_loop.Io", "type": "object",
                "properties": {"output": STR, "on": {"type": "boolean"}, "step": {"type": ["integer", "null"]}}},
    "/servo": {"title": "robot_loop.ServoEvent"} | EVENT,
    "/kit/log": {"title": "robot_loop.KitEvent"} | EVENT,
    "/frame_timing": {
        "title": "robot_loop.FrameTiming",
        "type": "object",
        "properties": {"camera": STR, "source": STR} | {k: {"type": "integer"} for k in ("n", "grab_n", "dropped_total", "queue_len")}
        | {k: NUM for k in ("t_mono", "t_wall")},
    },
    "/operator": {"title": "robot_loop.OperatorNote", "type": "object", "properties": {"note": STR}},
}


def ns(iso: str) -> int:
    return int(datetime.fromisoformat(iso).timestamp() * 1e9)


def stamp(t: int) -> dict:
    return {"sec": t // 10**9, "nsec": t % 10**9}


def quaternion(w: float, p: float, r: float) -> dict:
    """A FANUC W, P, R orientation in degrees (turns about fixed X, then Y, then Z) as a unit quaternion."""
    cx, sx = math.cos(math.radians(w) / 2), math.sin(math.radians(w) / 2)
    cy, sy = math.cos(math.radians(p) / 2), math.sin(math.radians(p) / 2)
    cz, sz = math.cos(math.radians(r) / 2), math.sin(math.radians(r) / 2)
    return {
        "x": sx * cy * cz - cx * sy * sz,
        "y": cx * sy * cz + sx * cy * sz,
        "z": cx * cy * sz - sx * sy * cz,
        "w": cx * cy * cz + sx * sy * sz,
    }


def tool_pose(tool: dict, t: int) -> dict:
    """The arm's tool pose from x, y, z in millimetres and w, p, r in degrees, as a foxglove.PoseInFrame in metres."""
    return {
        "timestamp": stamp(t),
        "frame_id": "world",
        "pose": {
            "position": {k: tool[k] / 1000 for k in "xyz"},
            "orientation": quaternion(tool.get("w", 0.0), tool.get("p", 0.0), tool.get("r", 0.0)),
        },
    }


def rotation(columns) -> dict:
    """The unit quaternion of a rotation whose columns are the turned frame's x, y and z axes in its parent."""
    (m00, m10, m20), (m01, m11, m21), (m02, m12, m22) = columns
    if m00 + m11 + m22 > 0:
        s = math.sqrt(1 + m00 + m11 + m22) * 2
        q = ((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, s / 4)
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1 + m00 - m11 - m22) * 2
        q = (s / 4, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s)
    elif m11 > m22:
        s = math.sqrt(1 + m11 - m00 - m22) * 2
        q = ((m01 + m10) / s, s / 4, (m12 + m21) / s, (m02 - m20) / s)
    else:
        s = math.sqrt(1 + m22 - m00 - m11) * 2
        q = ((m02 + m20) / s, (m12 + m21) / s, s / 4, (m10 - m01) / s)
    return dict(zip("xyzw", q))


def transform(child: str, t: int, translation: dict, turn: dict) -> dict:
    return {"timestamp": stamp(t), "parent_frame_id": "world", "child_frame_id": child,
            "translation": translation, "rotation": turn}


def camera_frame(setup: CameraSetup, t: int) -> dict:
    """Where a camera sits in `world`, in metres, with OpenCV axes: x right, y down, z along its view."""
    position = dict(zip("xyz", (v / 1000 for v in setup.pose.position)))
    return transform(setup.name, t, position, rotation(axes(setup.pose)))


def tool_frame(tool: dict, t: int) -> dict:
    pose = tool_pose(tool, t)["pose"]
    return transform(TOOL_FRAME, t, pose["position"], pose["orientation"])


def camera_frames(setups, start: int, end: int) -> list[tuple[int, dict]]:
    """The cameras' frames once a second from start, and at end, so a viewer that seeks anywhere finds them."""
    if not setups:
        return []
    return [(t, {"transforms": [camera_frame(s, t) for s in setups]}) for t in [*range(start, end, SECOND), end]]


def calibration(setup: CameraSetup, t: int, width: int | None = None) -> dict:
    """A camera's lens as a foxglove.CameraCalibration for pictures `width` pixels wide, with its pose and any granted fps beside it."""
    k = (width or setup.width) / setup.width
    i = setup.intrinsics
    fx, fy, cx, cy = i.fx * k, i.fy * k, i.cx * k, i.cy * k
    return {
        "timestamp": stamp(t), "frame_id": setup.name,
        "width": round(setup.width * k), "height": round(setup.height * k),
        "distortion_model": "plumb_bob", "D": list(i.distortion),
        "K": [fx, 0, cx, 0, fy, cy, 0, 0, 1], "R": [1, 0, 0, 0, 1, 0, 0, 0, 1],
        "P": [fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0], "pose": to_dict(setup)["pose"],
    } | ({} if setup.fps is None else {"fps": setup.fps})


def jpeg_width(body: bytes) -> int | None:
    """A JPEG's width from its frame header, or None when the bytes are not a JPEG."""
    i = 2
    while body[:2] == b"\xff\xd8" and i + 9 <= len(body) and body[i] == 0xFF:
        marker, length = body[i + 1], int.from_bytes(body[i + 2:i + 4], "big")
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            return int.from_bytes(body[i + 7:i + 9], "big")
        i += 2 + length
    return None


def mission_metadata(row: dict) -> dict:
    """An episode row's facts that Alloy turns into mission filters; `block` flattens to block.kind and block.colour."""
    block = row.get("block") or {}
    return {
        "recording": "episode", "episode_id": row["id"], "source": row["source"],
        "batch_id": row.get("batch_id", ""), "policy_version": row["policy_version"],
        "task": row.get("task", "place"), "level": row.get("level", 0), "stack_id": row.get("stack_id", ""),
        "outcome": row["outcome"], "cause": row.get("cause", ""), "labelled_by": row.get("labelled_by", ""),
        "block": {"kind": block.get("kind", ""), "colour": block.get("colour", "")},
    }


def flat(meta: dict) -> dict[str, str]:
    """Metadata as an MCAP metadata record's strings, nested keys joined with dots."""
    out = {}
    for k, v in meta.items():
        out |= {f"{k}.{kk}": vv for kk, vv in flat(v).items()} if isinstance(v, dict) else {k: str(v)}
    return out


def _recorder(out):
    """An MCAP writer on `out` and a function that opens each topic's channel once, with its schema."""
    from mcap.writer import Writer

    w = Writer(out)
    w.start(profile="", library="robot-loop")
    channels: dict[str, int] = {}

    def channel(topic: str, schema: dict) -> int:
        if topic not in channels:
            if schema["title"] == JOINT_STATE:
                sid = w.register_schema(name=JOINT_STATE, encoding="ros2msg", data=JOINT_STATE_MSGDEF.encode())
                channels[topic] = w.register_channel(topic=topic, message_encoding="cdr", schema_id=sid)
            else:
                sid = w.register_schema(name=schema["title"], encoding="jsonschema", data=json.dumps(schema).encode())
                channels[topic] = w.register_channel(topic=topic, message_encoding="json", schema_id=sid)
        return channels[topic]

    return w, channel


def _joints(t: int, name: list, position: list) -> bytes:
    from mcap_ros2._dynamic import serialize_dynamic

    encode_joints = serialize_dynamic(JOINT_STATE, JOINT_STATE_MSGDEF)[JOINT_STATE]
    return encode_joints({"header": {"stamp": {"sec": t // 10**9, "nanosec": t % 10**9}, "frame_id": "world"},
                          "name": name, "position": position, "velocity": [], "effort": []})


def _image(camera: str, t: int, body: bytes, fmt: str = "jpeg") -> dict:
    return {"timestamp": stamp(t), "frame_id": camera, "format": fmt, "data": base64.b64encode(body).decode()}


def picture_time(name: str, ep: Episode) -> int:
    """When a bundle picture was taken: a before picture at the start, move<NN> when move NN ended, others at the end."""
    when = name.split("-", 1)[0]
    if when == "before":
        return ns(ep.time)
    n = when.removeprefix("move")
    if when.startswith("move") and n.isdigit() and 0 < int(n) <= len(ep.moves):
        return ns(ep.moves[int(n) - 1].get("done_at") or ep.time)
    return ns(ep.ended_at or ep.time)


def encode(ep: Episode, images: dict[str, bytes], cameras: tuple[CameraSetup, ...] = ()) -> bytes:
    out = io.BytesIO()
    w, channel = _recorder(out)

    def put(topic: str, t: int, msg: dict, seq: int = 0, schema: dict | None = None) -> None:
        w.add_message(channel(topic, schema or SCHEMAS[topic]), t, json.dumps(msg).encode(), t, seq)

    start, end = ns(ep.time), ns(ep.ended_at or ep.time)
    put("/episode", start, {
        "episode_id": ep.id, "batch_id": ep.batch_id, "source": ep.source, "policy_version": ep.policy_version,
        "task": ep.task, "level": ep.level, "stack_id": ep.stack_id,
        "block": vars(ep.block), "target": vars(ep.target), "correction": vars(ep.correction), "place": vars(ep.place),
        "truth": ep.truth,
    })
    for setup in cameras:
        width = next((jpeg_width(b) for n, b in sorted(images.items()) if n.endswith(f"-{setup.name}.jpg")), None)
        put(f"/camera/{setup.name}/calibration", start, calibration(setup, start, width), schema=CALIBRATION)
    for n, (t, msg) in enumerate(camera_frames(cameras, start, end)):
        put("/tf", t, msg, n, TRANSFORMS)
    for i, m in enumerate(ep.moves):
        t = ns(m.get("done_at") or ep.time)
        put("/moves", t, {"index": i, **m}, i)
        state = m.get("state") or {}
        if all(k in state.get("tool", {}) for k in "xyz"):
            put("/arm/tool_pose", t, tool_pose(state["tool"], t), i, POSE)
            put("/tf", t, {"transforms": [tool_frame(state["tool"], t)]}, i, TRANSFORMS)
        if "joints" in state:
            body = _joints(t, state["joints"]["name"], state["joints"]["position"])
            w.add_message(channel("/arm/joints", {"title": JOINT_STATE}), t, body, t, i)
    put("/seen", end, {"blocks": ep.seen})
    put("/label", end, vars(first_label(ep)))
    for name, body in sorted(images.items()):
        camera = name.rsplit(".", 1)[0].split("-", 1)[-1]
        t = picture_time(name, ep)
        msg = _image(camera, t, body)
        w.add_message(channel(f"/camera/{camera}", IMAGE), t, json.dumps(msg).encode(), t, 0)
    w.add_metadata(name="robot-loop", data=flat(mission_metadata(asdict(ep))))
    w.finish()
    return out.getvalue()


def encode_run(out, attempts, metadata: dict) -> None:
    """Copies the attempt recordings and adds a timestamped index for the run."""
    from mcap.reader import make_reader

    w, channel = _recorder(out)
    index = channel("/run/attempt", {"title": "robot_loop.RunAttempt", "type": "object"})
    schemas = {}
    channels = {}
    for seq, (row, data) in enumerate(attempts):
        entry = mission_metadata(row)
        entry.update(started_at=row["time"], ended_at=row.get("ended_at") or row["time"])
        start = ns(entry["started_at"])
        w.add_message(index, start, json.dumps(entry).encode(), start, seq)

        for schema, ch, msg in make_reader(io.BytesIO(data)).iter_messages():
            definition = (schema.name, schema.encoding, schema.data) if schema else None
            sid = 0
            if definition is not None:
                if definition not in schemas:
                    schemas[definition] = w.register_schema(*definition)
                sid = schemas[definition]
            key = (ch.topic, ch.message_encoding, sid, tuple(sorted(ch.metadata.items())))
            if key not in channels:
                channels[key] = w.register_channel(ch.topic, ch.message_encoding, sid, ch.metadata)
            w.add_message(channels[key], msg.log_time, msg.data, msg.publish_time, msg.sequence)

    w.add_metadata(name="robot-loop", data=flat(metadata))
    w.finish()


def session_schema(topic: str) -> dict:
    """The schema a session recording uses for a topic."""
    if topic.startswith("/camera/"):
        return CALIBRATION if topic.endswith("/calibration") else IMAGE
    known = {"/arm/tool_pose": POSE, "/arm/joints": {"title": JOINT_STATE}, "/tf": TRANSFORMS}
    return known.get(topic) or SESSION_SCHEMAS[topic]


def encode_session(out, messages, attachments: dict[str, bytes], metadata: dict[str, str]) -> None:
    """Writes a session's messages, each (topic, Unix nanoseconds, body), its attachments and metadata to `out`.

    Tool poses come in millimetres and degrees, joints in radians and pictures as JPEG bytes."""
    w, channel = _recorder(out)
    seq: dict[str, int] = {}
    for topic, t, msg in messages:
        ch = channel(topic, session_schema(topic))
        n = seq[topic] = seq.get(topic, -1) + 1
        if topic == "/arm/joints":
            body = _joints(t, msg["name"], msg["position"])
        elif topic == "/arm/tool_pose":
            body = json.dumps(tool_pose(msg, t)).encode()
            frame = json.dumps({"transforms": [tool_frame(msg, t)]}).encode()
            m = seq["/tf"] = seq.get("/tf", -1) + 1
            w.add_message(channel("/tf", TRANSFORMS), t, frame, t, m)
        elif topic.startswith("/camera/") and "data" in msg:
            body = json.dumps(_image(topic.split("/")[2], t, msg["data"], msg["format"])).encode()
        else:
            body = json.dumps(msg).encode()
        w.add_message(ch, t, body, t, n)
    for name, data in sorted(attachments.items()):
        w.add_attachment(log_time=0, create_time=0, name=name, media_type="application/octet-stream", data=data)
    w.add_metadata(name="robot-loop", data=metadata)
    w.finish()


def topics(data: bytes) -> dict[str, int]:
    """Each topic in a recording and its message count."""
    from mcap.reader import make_reader

    summary = make_reader(io.BytesIO(data)).get_summary()
    return {c.topic: summary.statistics.channel_message_counts.get(c.id, 0) for c in summary.channels.values()}
