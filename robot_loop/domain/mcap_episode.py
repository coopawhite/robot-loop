"""One attempt as an MCAP recording: its facts, each move, the arm's pose and joints after it, the camera correction looks, what the cameras saw, its label and pictures.

Pictures, poses and joints use the open Foxglove and ROS 2 schemas; the attempt's own topics use robot_loop schemas."""

import base64
import io
import json
import math
from datetime import datetime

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
            "answer": STR, "sent_at": STR, "done_at": STR,
            "state": {"type": "object", "description": "what the arm reported after the move: tool, joints, holding"},
            "servo": {"type": "string", "description": "pick or place when the camera correction loop sent the move"},
        },
    },
    "/servo": {
        "title": "robot_loop.ServoLook",
        "type": "object",
        "properties": {
            "stage": STR, "look": {"type": "integer"}, "at": STR, "verdict": STR, "how": STR, "reason": STR,
            "aim": {"type": "array", "items": NUM, "description": "x, y in WORLD mm"},
            "cup": {"type": ["array", "null"], "items": NUM, "description": "x, y in WORLD mm, null when not seen"},
            "yaw": {"type": ["number", "null"]}, "error": {"type": ["number", "null"]},
            "nudge": {"type": "array", "items": NUM, "description": "dx, dy in mm"},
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


def encode(ep: Episode, images: dict[str, bytes]) -> bytes:
    from mcap.writer import Writer

    out = io.BytesIO()
    w = Writer(out)
    w.start(profile="", library="robot-loop")

    def channel(topic: str, schema: dict) -> int:
        sid = w.register_schema(name=schema["title"], encoding="jsonschema", data=json.dumps(schema).encode())
        return w.register_channel(topic=topic, message_encoding="json", schema_id=sid)

    def put(ch: int, t: int, msg: dict, seq: int = 0) -> None:
        w.add_message(ch, t, json.dumps(msg).encode(), t, seq)

    def arm_channels() -> tuple[int, int, object]:
        from mcap_ros2._dynamic import serialize_dynamic

        sid = w.register_schema(name=JOINT_STATE, encoding="ros2msg", data=JOINT_STATE_MSGDEF.encode())
        joints = w.register_channel(topic="/arm/joints", message_encoding="cdr", schema_id=sid)
        return channel("/arm/tool_pose", POSE), joints, serialize_dynamic(JOINT_STATE, JOINT_STATE_MSGDEF)[JOINT_STATE]

    ch = {topic: channel(topic, schema) for topic, schema in SCHEMAS.items()}
    start, end = ns(ep.time), ns(ep.ended_at or ep.time)
    put(ch["/episode"], start, {
        "episode_id": ep.id, "batch_id": ep.batch_id, "source": ep.source, "policy_version": ep.policy_version,
        "task": ep.task, "level": ep.level, "stack_id": ep.stack_id,
        "block": vars(ep.block), "target": vars(ep.target), "correction": vars(ep.correction), "place": vars(ep.place),
        "truth": ep.truth,
    })
    pose_ch = joints_ch = encode_joints = None
    for i, m in enumerate(ep.moves):
        t = ns(m.get("done_at") or ep.time)
        put(ch["/moves"], t, {"index": i, **m}, i)
        state = m.get("state") or {}
        if ("tool" in state or "joints" in state) and pose_ch is None:
            pose_ch, joints_ch, encode_joints = arm_channels()
        if "tool" in state:
            put(pose_ch, t, tool_pose(state["tool"], t), i)
        if "joints" in state:
            msg = {"header": {"stamp": {"sec": t // 10**9, "nanosec": t % 10**9}, "frame_id": "world"},
                   "name": state["joints"]["name"], "position": state["joints"]["position"],
                   "velocity": [], "effort": []}
            w.add_message(joints_ch, t, encode_joints(msg), t, i)
    for i, look in enumerate(ep.servo):
        put(ch["/servo"], ns(look.get("at") or ep.time), look, i)
    put(ch["/seen"], end, {"blocks": ep.seen})
    put(ch["/label"], end, vars(first_label(ep)))
    cameras: dict[str, int] = {}
    for name, body in sorted(images.items()):
        camera = name.rsplit(".", 1)[0].split("-", 1)[-1]
        if camera not in cameras:
            cameras[camera] = channel(f"/camera/{camera}", IMAGE)
        t = start if name.startswith("before") else end
        put(cameras[camera], t, {"timestamp": stamp(t), "frame_id": camera,
                                 "format": "jpeg", "data": base64.b64encode(body).decode()})
    w.add_metadata(name="robot-loop", data={"episode_id": ep.id, "batch_id": ep.batch_id, "source": ep.source,
                                            "policy_version": str(ep.policy_version), "task": ep.task,
                                            "level": str(ep.level), "stack_id": ep.stack_id})
    w.finish()
    return out.getvalue()
