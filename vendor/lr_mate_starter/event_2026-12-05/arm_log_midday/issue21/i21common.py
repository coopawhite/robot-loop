"""Shared bits for the issue #21 pack: config, session file, read-only position read, geometry checks.

Standard library only (numpy is not needed here).  Nothing in this file writes to the robot: the only network
call is an HTTP GET of /KCL/show curpos, the same page lab/robots.py WebRegisterRobot.state() reads.
"""
from __future__ import annotations

import json
import math
import os
import re
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
CONFIG = HERE / "config.json"
SESSION = HERE / "session.json"
LAST = HERE / "last.txt"


def load_config(path=None) -> dict:
    with open(path or CONFIG, encoding="utf-8") as f:
        return json.load(f)


def sheet_z(cfg) -> float:
    return float(cfg["pr21"][2])


def taught_r(cfg) -> float:
    return float(cfg["pr21"][5])


# ------------------------------------------------------------------ session file
def empty_session() -> dict:
    return {"spots": {}, "bricks": {}, "hover300": None, "suction": {}, "log": []}


def load_session(path=None) -> dict:
    p = Path(path or SESSION)
    if not p.exists():
        return empty_session()
    with open(p, encoding="utf-8") as f:
        s = json.load(f)
    base = empty_session()
    base.update(s)
    return base


def save_session(s: dict, path=None) -> None:
    p = Path(path or SESSION)
    tmp = p.with_suffix(".json.tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(s, f, indent=1)
    os.replace(tmp, p)


def stamp() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S")


# ------------------------------------------------------------------ reading the arm (read only)
_CURPOS = re.compile(r"\b([XYZWPR]):\s*(-?[\d.]+)")


def parse_curpos(txt: str):
    vals = dict(_CURPOS.findall(txt))
    pose = []
    for k in "XYZWPR":
        try:
            pose.append(float(vals[k]))
        except (KeyError, ValueError):
            pose.append(float("nan"))
    return pose


def read_pose(host: str, timeout: float = 3.0):
    """[X, Y, Z, W, P, R] from the controller's web server (GET only).  Z is the FLANGE (tool 1)."""
    url = f"http://{host}/KCL/show%20curpos"
    with urllib.request.urlopen(url, timeout=timeout) as r:
        txt = r.read().decode("latin-1")
    pose = parse_curpos(txt)
    if any(math.isnan(v) for v in pose):
        raise RuntimeError("could not read the position from the controller (/KCL/show curpos)")
    return pose


def parse_pose_arg(s: str):
    parts = [float(v) for v in s.replace(" ", "").split(",")]
    if len(parts) != 6:
        raise ValueError(f"--pose needs x,y,z,w,p,r (got {s!r})")
    return parts


class PoseSource:
    """Each read() gives the next --pose (the last one repeats), or reads the controller when none was given."""

    def __init__(self, poses, host):
        self.poses = [parse_pose_arg(p) for p in (poses or [])]
        self.host = host
        self.i = 0

    @property
    def fake(self) -> bool:
        return bool(self.poses)

    def read(self):
        if self.poses:
            p = self.poses[min(self.i, len(self.poses) - 1)]
            self.i += 1
            return list(p)
        return read_pose(self.host)


# ------------------------------------------------------------------ geometry
def wrap180(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def brick_angle(r: float, cfg) -> float:
    """Brick angle from the cup's R, folded into (-90, 90]: a brick looks the same turned 180 degrees."""
    a = wrap180(r - taught_r(cfg))
    if a > 90.0:
        a -= 180.0
    elif a <= -90.0:
        a += 180.0
    return a


def norm_r(r: float, cfg) -> float:
    """The R TOUCH2 can reach for this brick: taught R + angle in (-90, 90]."""
    return round(taught_r(cfg) + brick_angle(r, cfg), 3)


def tilt_deg(w: float, p: float) -> float:
    """How far the cup is from pointing straight down (W +-180, P 0), in degrees."""
    return max(abs(wrap180(w - 180.0)), abs(wrap180(p)))


def in_box(x, y, box) -> bool:
    return box["x"][0] <= x <= box["x"][1] and box["y"][0] <= y <= box["y"][1]


def rect(x, y, angle_deg, size, long_axis="x"):
    """Corners of a size[0] x size[1] footprint centred on (x, y), long side along WORLD x (or y) at angle 0."""
    L, W = size
    a = math.radians(angle_deg + (90.0 if long_axis == "y" else 0.0))
    ux, uy = math.cos(a), math.sin(a)
    vx, vy = -uy, ux
    hl, hw = L / 2.0, W / 2.0
    return [(x + sx * hl * ux + sy * hw * vx, y + sx * hl * uy + sy * hw * vy)
            for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]


def _seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def _overlap(P, Q) -> bool:
    for poly in (P, Q):
        n = len(poly)
        for i in range(n):
            ex, ey = poly[(i + 1) % n][0] - poly[i][0], poly[(i + 1) % n][1] - poly[i][1]
            ax, ay = -ey, ex
            pp = [ax * v[0] + ay * v[1] for v in P]
            qq = [ax * v[0] + ay * v[1] for v in Q]
            if max(pp) < min(qq) or max(qq) < min(pp):
                return False
    return True


def edge_gap(P, Q) -> float:
    """Shortest distance between two convex polygons' edges (0 if they overlap)."""
    if _overlap(P, Q):
        return 0.0
    d = float("inf")
    for A, B in ((P, Q), (Q, P)):
        for v in A:
            for i in range(len(B)):
                d = min(d, _seg_dist(v, B[i], B[(i + 1) % len(B)]))
    return d


def brick_gap(s1, s2, cfg) -> float:
    """Worst case edge gap between two bricks: we do not know which way the long side points at R 39.125, so
    both readings are tried and the smaller gap is returned."""
    size = cfg["footprint_mm"]
    a1, a2 = brick_angle(s1["r"], cfg), brick_angle(s2["r"], cfg)
    return min(edge_gap(rect(s1["x"], s1["y"], a1, size, ax), rect(s2["x"], s2["y"], a2, size, ax))
               for ax in ("x", "y"))


def expected_top(kind: str, level: int, cfg, below=None) -> float:
    """Height of the brick's top above the sheet: the bricks below (given, else the tower order) plus its own."""
    kinds = cfg["kinds"]
    if below is None:
        below = cfg["tower_order"][:level]
    if len(below) != level:
        raise ValueError(f"level {level} needs {level} bricks below")
    return round(sum(kinds[k] for k in below) + kinds[kind], 3)
