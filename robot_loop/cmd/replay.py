"""Real-to-sim replay: turns real sessions into sim setups, replays them on the laptop, and reports the sim-to-real gap.

uv run python -m robot_loop.cmd.replay setups SESSION_ID [--episode ID ...] --out sim/replays/NAME.json
uv run python -m robot_loop.cmd.replay dry sim/replays/NAME.json [--draws 20] --out outputs/replay/dry.json
uv run python -m robot_loop.cmd.replay report sim/replays/NAME.json RESULTS.json
"""

import argparse
import base64
import io
import json
import math
import random
from dataclasses import asdict, replace
from pathlib import Path

from robot_loop.adapters import block_file
from robot_loop.adapters.fake.world import World, by_kind
from robot_loop.adapters.isaac.body import CAMERA_FILES, CAMERAS, sight
from robot_loop.adapters.isaac.touch import (
    CALIBRATED_MIN_PRESS_MM,
    SHEET_Z,
    inside_limits,
)
from robot_loop.adapters.robot import calibration
from robot_loop.application.replay import replay
from robot_loop.domain import camera
from robot_loop.domain import replay as rp
from robot_loop.domain.model import Block
from robot_loop.domain.moves import CUP_GRIP, CUP_OFF
from robot_loop.domain.tool import flange_for, real_cup, turned

CALIBRATION = Path("calibration/robot.json")
SHUFFLE_BRICK = "yellow_2x4_1"


def session_messages(data: bytes) -> tuple[list, dict[str, list[tuple[int, bytes]]]]:
    """A session recording's /moves, /arm/io and /label messages, and each camera's pictures by time."""
    from mcap.reader import make_reader

    messages, pictures = [], {}
    for _, channel, m in make_reader(io.BytesIO(data)).iter_messages():
        topic = channel.topic
        if topic in ("/moves", "/arm/io", "/label"):
            messages.append((topic, m.log_time, json.loads(m.data)))
        elif topic.startswith("/camera/") and not topic.endswith("/calibration"):
            pictures.setdefault(topic.split("/")[2], []).append((m.log_time, base64.b64decode(json.loads(m.data)["data"])))
    return messages, pictures


def seen_in_shots(messages, pictures) -> dict[str, tuple[float, float, float]]:
    """Where `look` puts the brick in each labelled shot, from each camera's first picture after the label."""
    import cv2
    import numpy as np

    from robot_loop.adapters.robot import cameras, vision

    cal = calibration.load(CALIBRATION)
    setups = [cameras.load(CAMERA_FILES / f"{c}.json") for c in CAMERAS]
    look = vision.make_vision(cal, setups, block_file.load())
    out = {}
    for topic, t, m in messages:
        if topic != "/label" or not m.get("shot") or not m.get("bricks"):
            continue
        frames = []
        for c in CAMERAS:
            after = [p for when, p in sorted(pictures.get(c, [])) if when >= t]
            frames.append(cv2.imdecode(np.frombuffer(after[0], np.uint8), cv2.IMREAD_COLOR) if after else None)
        if all(f is not None for f in frames):
            b = m["bricks"][0]
            flange = rp.cup_target((b["x"], b["y"]), b["angle"], cal.cup_offset)
            near = min(look(frames), key=lambda s: math.dist((s.x, s.y), flange))
            out[m["shot"]] = (near.x, near.y, near.angle)
    return out


def setups(a) -> None:
    from robot_loop.cmd import wiring

    store = wiring.r2()
    cup = calibration.load(CALIBRATION).cup_offset
    date, _, hhmmss = a.session.partition("-session-")
    messages, pictures = session_messages(store.get(f"raw/robot/{date}/session-{hhmmss}/session.mcap"))
    seen = seen_in_shots(messages, pictures)
    steps = rp.shuffle_steps(messages, seen, cup, SHUFFLE_BRICK)
    names = {}
    for n in sorted(block_file.load()):
        names.setdefault(n.rsplit("_", 1)[0], []).append(n)
    for e in a.episode:
        key = next(iter(store.keys("raw/robot/", f"{e}/episode.json")))
        try:
            steps.append(rp.episode_step(json.loads(store.get(key)), names, cup))
        except ValueError as err:
            print(f"left out: {err}")
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps({"session": a.session, "cup_offset_mm": cup, "steps": [asdict(s) for s in steps]}, indent=1))
    print(f"wrote {len(steps)} steps to {a.out}")


class DryBody:
    """The replay's laptop stand-in for SimBody: the fake world's suction rule, and the sim's cup and calibrated cameras."""

    def __init__(self, rng: random.Random):
        self.rng = rng
        self.kinds = block_file.load()
        cams = {c: camera.from_dict(json.loads((CAMERA_FILES / f"{c}.json").read_text())) for c in CAMERAS}
        self.sight = sight(cams, rng)
        self.cup = calibration.load(CALIBRATION).cup_offset
        self.real_cup = real_cup(rng, self.cup)
        self.world, self.names, self.lip = None, [], (120.0, 440.0, 300.0)

    def set_scene(self, bricks):
        k = by_kind(self.kinds)
        self.names = [n for n, *_ in bricks]
        self.world = World([Block(k[n.rsplit("_", 1)[0]].colour, n.rsplit("_", 1)[0], x, y, a, k[n.rsplit("_", 1)[0]].height)
                            for n, x, y, a in bricks], rng=self.rng)

    def move(self, x, y, height, cup, angle):
        fx, fy = flange_for(x, y, angle, self.cup)
        if not inside_limits(fx, fy, height, angle):
            return "rejected"
        ox, oy = turned(self.real_cup, angle)
        self.lip = (fx + ox, fy + oy, height)
        w = self.world
        if cup == CUP_GRIP and w.held is None and all(
            b.top - height < CALIBRATED_MIN_PRESS_MM for b in w.blocks if math.dist((b.x, b.y), self.lip[:2]) <= w.kinds[b.kind].cup_room
        ):
            cup = CUP_OFF
        w.arrived(fx + ox, fy + oy, height, cup)
        return "arrived"

    def state(self):
        return {"holding": self.world.held is not None}

    def truth_of(self, name):
        return self.world.blocks[self.names.index(name)]

    def cup_tip_mm(self):
        return self.lip

    def look(self):
        lip = (self.lip[0], self.lip[1], SHEET_Z + self.lip[2])
        return [replace(b, x=x, y=y, name=n) for n, b in zip(self.names, self.world.blocks)
                for x, y in [camera.see(self.sight, b.x, b.y, b.top, lip, self.rng)]]


def dry(a) -> None:
    steps = rp.steps_from(json.loads(a.setups.read_text()))
    results = []
    for d in range(a.draws):
        body = DryBody(random.Random(a.seed * 1000 + d))
        results += [{**replay(body, s, body.set_scene, body.truth_of, body.cup_tip_mm), "draw": d} for s in steps]
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps({"results": results}, indent=1))
    print(f"wrote {len(results)} results to {a.out}")


def report(a) -> None:
    data = json.loads(a.setups.read_text())
    steps = rp.steps_from(data)
    cup = tuple(data["cup_offset_mm"])
    results = json.loads(a.results.read_text())["results"]
    placed = [(*s.place, *s.seen) for s in steps if s.place and s.seen and s.lifted]
    print(json.dumps({"gaps": rp.gaps(steps, results, cup), "fit": rp.fit_cup(placed) if len(placed) >= 3 else None,
                      "cup_offset_mm": cup}, indent=1))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(required=True)
    s = sub.add_parser("setups", help="build a replay's setups from a session in R2")
    s.add_argument("session", help="such as 2026-12-05-session-124350")
    s.add_argument("--episode", action="append", default=[], help="a robot attempt id to add")
    s.add_argument("--out", type=Path, required=True)
    s.set_defaults(run=setups)
    d = sub.add_parser("dry", help="replay the setups on the laptop's fake world and the sim's camera model")
    d.add_argument("setups", type=Path)
    d.add_argument("--draws", type=int, default=20)
    d.add_argument("--seed", type=int, default=1)
    d.add_argument("--out", type=Path, required=True)
    d.set_defaults(run=dry)
    r = sub.add_parser("report", help="the gap between a replay's results and the real steps")
    r.add_argument("setups", type=Path)
    r.add_argument("results", type=Path)
    r.set_defaults(run=report)
    a = ap.parse_args()
    a.run(a)


if __name__ == "__main__":
    main()
