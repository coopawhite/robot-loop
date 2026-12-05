"""Alastair's kit logs (`realarm` run logs, capture sessions, robot read-outs and #37 step folders) as session messages.

A message is (topic, time in Unix nanoseconds, body); `mcap_episode.encode_session` writes them with the #61 topics."""

import math
import re
from datetime import datetime
from zoneinfo import ZoneInfo

SYDNEY = ZoneInfo("Australia/Sydney")
TOPICS_61 = (
    "/camera/<name>", "/camera/<name>/calibration", "/arm/joints", "/arm/tool_pose", "/arm/registers", "/arm/io",
    "/moves", "/servo", "/frame_timing", "/operator", "/label",
)
Message = tuple[str, int, dict]


def local_ns(text: str) -> int:
    """A kit wall time such as "2026-12-05 13:12:33 (Sydney)", in Sydney time, as Unix nanoseconds."""
    when = datetime.fromisoformat(text.split(" (")[0])
    return int((when if when.tzinfo else when.replace(tzinfo=SYDNEY)).timestamp() * 10**9)


def iso(t: int) -> str:
    return datetime.fromtimestamp(t / 1e9, SYDNEY).isoformat(timespec="milliseconds")


def session_key(start: int) -> str:
    """Where a session's recording sits in the bucket, by its local start time."""
    when = datetime.fromtimestamp(start / 1e9, SYDNEY)
    return f"raw/robot/{when:%Y-%m-%d}/session-{when:%H%M%S}/session.mcap"


def run_start(lines: list[dict]) -> int:
    """A run log's start: `t` counts seconds from it and `wall` is truncated to whole seconds, so the latest
    `wall - t` is the closest bound."""
    return max(local_ns(e["wall"]) - round(e["t"] * 10**9) for e in lines)


def tool(pose: list) -> dict:
    return dict(zip("xyzwpr", pose))


def run_messages(lines: list[dict], start: int) -> list[Message]:
    """Every run-log line on /kit/log, plus its register writes and readbacks, moves, suction and servo looks."""
    out, move, index = [], None, 0
    for e in lines:
        t, kind = start + round(e["t"] * 10**9), e["kind"]
        out.append(("/kit/log", t, e))
        regs = {k: v for k, v in e.items() if re.fullmatch(r"R\d+|PR\d+", k)}
        if kind in ("send", "servo_send"):
            if regs:
                out.append(("/arm/registers", t, {"kind": "write", "step": e.get("step"), "registers": regs}))
            move = {"step": e.get("step"), "label": e.get("label", f"servo nudge {e.get('it')}"),
                    "to": e["target"], "sent_at": iso(t)} | {k: e[k] for k in ("expected_joints",) if k in e}
        elif kind in ("readback", "live_precheck"):
            pose = e.get("readback") or e.get("pose")
            out.append(("/arm/registers", t, {"kind": "readback", "step": e.get("step"), "registers": regs}))
            out.append(("/arm/tool_pose", t, tool(pose)))
            if move is not None and kind == "readback":
                out.append(("/moves", t, {"index": index, **move, "done_at": iso(t), "answer": "done",
                                          "err_mm": e.get("err_mm"), "state": {"tool": tool(pose)}}))
                move, index = None, index + 1
        elif kind.startswith("cup_v2"):
            out.append(("/arm/io", t, {"output": "suction", "on": e["on"], "step": e.get("step")}))
        elif kind.startswith("servo_"):
            out.append(("/servo", t, e))
    return out


def poll_messages(lines: list[dict]) -> list[Message]:
    """A capture session's read-only robot polls: each pose, and the registers when they were read."""
    out = []
    for e in lines:
        t = round(e["t_wall"] * 10**9)
        if not e.get("ok"):
            out.append(("/kit/log", t, {"kind": "robot_poll_failed", **e}))
            continue
        if all(v is not None for v in e["pose"]):
            out.append(("/arm/tool_pose", t, tool(e["pose"])))
        if e.get("regs"):
            out.append(("/arm/registers", t, {"kind": "poll", "registers": {f"R{k}": v for k, v in e["regs"].items()}}))
    return out


def frame_messages(camera: str, row: dict, jpeg: bytes, source: str) -> list[Message]:
    """One captured frame and its timing row from the capture index."""
    t = round(float(row["t_wall"]) * 10**9)
    timing = {"camera": camera, "source": source, "n": int(row["n"]), "grab_n": int(row["grab_n"] or 0),
              "t_mono": float(row["t_mono"]), "t_wall": float(row["t_wall"]),
              "dropped_total": int(row["dropped_total"] or 0), "queue_len": int(row["queue_len"] or 0)}
    return [(f"/camera/{camera}", t, {"data": jpeg, "format": "jpeg"}), ("/frame_timing", t, timing)]


def step_messages(positions: dict, images: dict[str, bytes]) -> list[Message]:
    """A #37 step folder: the commanded pose as the label, and each camera's picture at the time it was taken."""
    taken = local_ns(positions["taken"])
    shot_times = {c["label"]: local_ns(c["t"]) for c in positions.get("camera_log", [])}
    out = [("/label", taken, {"shot": positions["shot"], "arm": positions.get("arm", ""),
                              "bricks": positions.get("bricks", [])})]
    for camera, jpeg in sorted(images.items()):
        out.append((f"/camera/{camera}", shot_times.get(camera, taken), {"data": jpeg, "format": "jpeg"}))
    return out


def shuffle_messages(records: list[dict]) -> list[Message]:
    """The brick shuffle's records: each step's commanded place pose as its label, or why the step did not count."""
    return [("/label", local_ns(r["t"]), {
        "step": r["k"], "plan": r.get("plan", ""), "run_exit": r.get("run_exit"), "from": r.get("from"),
        "shot": r.get("shot", ""), "bricks": [r["truth"]] if "truth" in r else [], "note": r.get("note", ""),
    }) for r in records]


def one_label_per_shot(messages: list[Message]) -> list[Message]:
    """Drops a step folder's label when the shuffle records label the same shot."""
    recorded = {m["shot"] for topic, _, m in messages if topic == "/label" and "step" in m}
    return [msg for msg in messages if not (msg[0] == "/label" and "step" not in msg[2] and msg[2]["shot"] in recorded)]


def readout_messages(text: str) -> list[Message]:
    """A robot read-out text file: the tool pose, the joint angles and the numeric and position registers."""
    t = local_ns(re.search(r"robot read-out (\S+ \S+)", text)[1])
    sections = dict(re.findall(r"=== (\w[\w ]*?)\s+\(.*?\)\n(.*?)(?==== |\Z)", text, re.DOTALL))
    out = []
    axes = dict(re.findall(r"([XYZWPR]):\s*(-?[\d.]+)", sections.get("curpos", "")))
    if len(axes) == 6:
        out.append(("/arm/tool_pose", t, {k.lower(): float(v) for k, v in axes.items()}))
    joints = [float(v) for v in re.findall(r"\[\d\]\s+(-?[\d.e+-]+)", sections.get("joints", ""))[:6]]
    if len(joints) == 6:
        out.append(("/arm/joints", t, {"name": [f"J{i}" for i in range(1, 7)],
                                       "position": [math.radians(j) for j in joints]}))
    regs = {f"R{n}": float(v) for n, v in re.findall(r"\[(\d+)\] = (-?[\d.]+)", sections.get("NUMREG", ""))}
    for n, body in re.findall(r"\[1,(\d+)\] =.*?\n(.*?)(?=\[1,|\Z)", sections.get("POSREG", ""), re.DOTALL):
        pr = dict(re.findall(r"([XYZWPR]):\s*(-?[\d.]+)", body))
        if len(pr) == 6:
            regs[f"PR{n}"] = [float(pr[k]) for k in "XYZWPR"]
    if regs:
        out.append(("/arm/registers", t, {"kind": "readout", "registers": regs}))
    return out


def calibration(camera: dict, t: int) -> Message:
    """A calibration/cameras/*.json file as a foxglove.CameraCalibration, with its pose kept beside it."""
    i = camera["intrinsics"]
    fx, fy, cx, cy = i["fx"], i["fy"], i["cx"], i["cy"]
    return (f"/camera/{camera['name']}/calibration", t, {
        "timestamp": {"sec": t // 10**9, "nsec": t % 10**9}, "frame_id": camera["name"],
        "width": camera["image_size"][0], "height": camera["image_size"][1],
        "distortion_model": "plumb_bob", "D": i.get("distortion", []),
        "K": [fx, 0, cx, 0, fy, cy, 0, 0, 1], "R": [1, 0, 0, 0, 1, 0, 0, 0, 1],
        "P": [fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0], "pose": camera.get("pose", {}),
    })


def operator_messages(notes: str, t: int) -> list[Message]:
    return [("/operator", t, {"note": line.strip()}) for line in notes.splitlines() if line.strip()]


def missing_topics(topics: set[str]) -> list[str]:
    """The #61 topics a session has no message on."""
    has = {re.sub(r"^/camera/[^/]+", "/camera/<name>", t) for t in topics}
    return [t for t in TOPICS_61 if t not in has]
