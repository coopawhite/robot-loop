"""What the build loop remembers between steps and between sessions, and the per-session logs (core agent, 5 Dec).

Memory (runs/buildloop/memory.json, a .bak copy is kept before every write):
  place corrections per kind and level, keyed like the team's policy file ("D2@1": dx, dy, dyaw, press)
  pick corrections per kind ("D2": dx, dy, press)
Each measured error nudges the correction the other way, damped (half the error by default) and capped:
  at most 3 mm per step, 10 mm in total, 3 degrees of yaw; press grows 1 mm at a time up to 6 mm.
The same spirit as realcam's servo refine() and robot-loop's policy trainer.  export_policy() writes the
robot-loop policy JSON shape (docs/specs/policy.md) so the team's trainer can read it.

Session logs, under runs/buildloop/<session>/:
  log.txt        plain words, what the loop did and why (the doctor's diagnoses too)
  steps.jsonl    one JSON line per look, plan, result and decision
  summary.csv    one row per step result
  plans/         every plan file sent to the dry run
"""
from __future__ import annotations

import csv
import json
import math
import os
import shutil
import time
from dataclasses import asdict, dataclass, is_dataclass
from typing import Dict, List, Optional

from realarm import config as C

ROOT = os.path.join(C.ROOT, "runs", "buildloop")
MEMORY_FILE = os.path.join(ROOT, "memory.json")

DAMP = 0.5            # share of the measured error taken per step
STEP_CAP = 3.0        # mm per update
TOTAL_CAP = 10.0      # mm in total (each of dx, dy, and their length)
YAW_STEP_CAP = 1.5    # degrees per update
YAW_CAP = 3.0         # degrees in total
PRESS_STEP = 1.0      # mm per raise
PRESS_CAP = 6.0       # mm extra press at most (robot-loop: up to 6 mm)
DEAD_MM = 0.7         # errors smaller than this are camera noise: not learnt
DEAD_DEG = 0.5

# our kind + colour -> robot-loop's block kind names (vendor blocks.json, 5 Dec bricks)
ROBOT_LOOP_KINDS = {("D2", "yellow"): "yellow_2x4", ("D7", "khaki"): "khaki_tall_2x4", ("D7", "tan"): "khaki_tall_2x4"}


@dataclass
class Correction:
    dx: float = 0.0
    dy: float = 0.0
    dyaw: float = 0.0
    press: float = 0.0
    n: int = 0                     # measurements learnt from

    def as_dict(self):
        return {"dx": round(self.dx, 2), "dy": round(self.dy, 2), "dyaw": round(self.dyaw, 2),
                "press": round(self.press, 2), "n": self.n}


def place_key(kind: str, level: int) -> str:
    return f"{kind}@{int(level)}"


def _cap(v: float, cap: float) -> float:
    return max(-cap, min(cap, v))


class Memory:
    """Learnt corrections.  Nothing here moves the arm: the loop adds them to plan targets, and every plan still
    goes through brickplan's checks and the dry run."""

    def __init__(self, path: Optional[str] = "", data: Optional[dict] = None, damp: float = DAMP,
                 step_cap: float = STEP_CAP, total_cap: float = TOTAL_CAP, yaw_cap: float = YAW_CAP,
                 press_cap: float = PRESS_CAP, frozen: bool = False):
        self.path = MEMORY_FILE if path == "" else path      # "" = runs/buildloop/memory.json, None = no file
        path = self.path
        self.damp, self.step_cap, self.total_cap = float(damp), float(step_cap), float(total_cap)
        self.yaw_cap, self.press_cap = float(yaw_cap), float(press_cap)
        self.frozen = bool(frozen)       # evaluate: use the corrections, learn nothing
        d = data if data is not None else self._read(path)
        self.version = int(d.get("version", 0))
        self.places: Dict[str, Correction] = {k: self._clamp(Correction(**v)) for k, v in (d.get("place") or {}).items()}
        self.picks: Dict[str, Correction] = {k: self._clamp(Correction(**v)) for k, v in (d.get("pick") or {}).items()}
        self.history: List[dict] = list(d.get("history") or [])[-200:]
        self.sessions: List[str] = list(d.get("sessions") or [])
        self.dirty = False                   # learnt something not saved yet

    def _clamp(self, c: Correction) -> Correction:
        """The caps hold for values read from a file too (review S2)."""
        L = math.hypot(c.dx, c.dy)
        if L > self.total_cap:
            c.dx, c.dy = c.dx * self.total_cap / L, c.dy * self.total_cap / L
        c.dyaw = _cap(c.dyaw, self.yaw_cap)
        c.press = max(0.0, min(self.press_cap, c.press))
        return c

    @staticmethod
    def _read(path) -> dict:
        if path and os.path.isfile(path):
            try:
                with open(path, encoding="utf-8") as f:
                    return json.load(f)
            except (OSError, ValueError):
                bak = path + ".bak"
                if os.path.isfile(bak):
                    with open(bak, encoding="utf-8") as f:
                        return json.load(f)
        return {}

    # ---------------------------------------------------------------- reading
    def place(self, kind: str, level: int) -> Correction:
        """The place correction for kind@level.  A key not learnt yet borrows (dx, dy, dyaw; never press): the
        nearest learnt level of the same kind, else the mean of ALL learnt place corrections (the arm's error is
        mostly the same for every brick and height), else the kind's pick correction, else zero.  Borrowed values
        keep the caps."""
        k = place_key(kind, level)
        if k in self.places:
            return Correction(**asdict(self.places[k]))
        same = [(abs(int(key.split("@")[1]) - int(level)), c) for key, c in self.places.items()
                if key.split("@")[0] == kind and c.n > 0]
        if same:
            c = min(same, key=lambda t: t[0])[1]
            return self._capped(c.dx, c.dy, c.dyaw)
        learnt = [c for c in self.places.values() if c.n > 0]
        if learnt:
            n = len(learnt)
            return self._capped(sum(c.dx for c in learnt) / n, sum(c.dy for c in learnt) / n,
                                sum(c.dyaw for c in learnt) / n)
        if kind in self.picks and self.picks[kind].n > 0:
            c = self.picks[kind]
            return self._capped(c.dx, c.dy, c.dyaw)
        return Correction()

    def _capped(self, dx: float, dy: float, dyaw: float) -> Correction:
        L = math.hypot(dx, dy)
        if L > self.total_cap:
            dx, dy = dx * self.total_cap / L, dy * self.total_cap / L
        return Correction(dx, dy, _cap(dyaw, self.yaw_cap), 0.0, 0)

    def pick(self, kind: str) -> Correction:
        return Correction(**asdict(self.picks[kind])) if kind in self.picks else Correction()

    # ---------------------------------------------------------------- learning
    def _nudge(self, c: Correction, ex: float, ey: float, eyaw: Optional[float]) -> dict:
        """Move c against the error (seen - wanted), damped and capped.  Returns what changed."""
        before = c.as_dict()
        sx, sy = -self.damp * ex, -self.damp * ey
        L = math.hypot(sx, sy)
        if L > self.step_cap:
            sx, sy = sx * self.step_cap / L, sy * self.step_cap / L
        if math.hypot(ex, ey) < DEAD_MM:
            sx = sy = 0.0
        nx, ny = _cap(c.dx + sx, self.total_cap), _cap(c.dy + sy, self.total_cap)
        L = math.hypot(nx, ny)
        if L > self.total_cap:
            nx, ny = nx * self.total_cap / L, ny * self.total_cap / L
        c.dx, c.dy = nx, ny
        if eyaw is not None and abs(eyaw) >= DEAD_DEG:
            c.dyaw = _cap(c.dyaw + _cap(-self.damp * eyaw, YAW_STEP_CAP), self.yaw_cap)
        c.n += 1
        return {"before": before, "after": c.as_dict()}

    def learn_place(self, kind: str, level: int, ex: float, ey: float, eyaw: Optional[float] = None,
                    why: str = "") -> Optional[dict]:
        """A brick of `kind` put down at `level` landed (ex, ey) mm (robot, seen - wanted) and eyaw degrees off.
        Returns the change (None when frozen)."""
        if self.frozen:
            return None
        k = place_key(kind, level)
        c = self.places.get(k) or self.place(kind, level)
        self.places[k] = c
        ch = self._nudge(c, ex, ey, eyaw)
        self.dirty = True
        rec = {"t": round(time.time(), 1), "key": k, "what": "place", "err": [round(ex, 2), round(ey, 2),
               None if eyaw is None else round(eyaw, 2)], **ch, "why": why}
        self.history.append(rec)
        return rec

    def learn_pick(self, kind: str, ex: float, ey: float, why: str = "") -> Optional[dict]:
        """The cup was measured (ex, ey) mm off the brick's centre at a pick (e.g. by the wrist camera)."""
        if self.frozen:
            return None
        c = self.picks.setdefault(kind, Correction())
        ch = self._nudge(c, ex, ey, None)
        self.dirty = True
        rec = {"t": round(time.time(), 1), "key": kind, "what": "pick", "err": [round(ex, 2), round(ey, 2)], **ch,
               "why": why}
        self.history.append(rec)
        return rec

    def raise_press(self, kind: str, level: Optional[int] = None, by: float = PRESS_STEP, why: str = "") \
            -> Optional[dict]:
        """Press harder: at the place of kind@level, or (level None) at the pick of kind.  Capped at press_cap."""
        if self.frozen:
            return None
        if level is None:
            c, key = self.picks.setdefault(kind, Correction()), kind
        else:
            key = place_key(kind, level)
            c = self.places.get(key) or self.place(kind, level)
            self.places[key] = c
        old = c.press
        c.press = min(self.press_cap, c.press + min(abs(by), PRESS_STEP))
        self.dirty = True
        rec = {"t": round(time.time(), 1), "key": key, "what": "press", "before": round(old, 2),
               "after": round(c.press, 2), "why": why}
        self.history.append(rec)
        return rec if c.press != old else dict(rec, note=f"press already at the {self.press_cap:.0f} mm cap")

    # ---------------------------------------------------------------- saving
    def as_dict(self) -> dict:
        return {"version": self.version, "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "caps": {"damp": self.damp, "step_mm": self.step_cap, "total_mm": self.total_cap,
                         "yaw_deg": self.yaw_cap, "press_mm": self.press_cap},
                "place": {k: v.as_dict() for k, v in sorted(self.places.items())},
                "pick": {k: v.as_dict() for k, v in sorted(self.picks.items())},
                "sessions": self.sessions[-50:], "history": self.history[-200:]}

    def save(self, session: str = "") -> Optional[str]:
        """Write memory.json (the old one is copied to memory.json.bak first).  Each save is a new version."""
        if self.frozen or not self.path:
            return None
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        if os.path.isfile(self.path):
            shutil.copy2(self.path, self.path + ".bak")
        self.version += 1
        if session and session not in self.sessions:
            self.sessions.append(session)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.as_dict(), f, indent=1)
        os.replace(tmp, self.path)
        self.dirty = False
        return self.path

    def to_policy(self, colours: Optional[Dict[str, str]] = None) -> dict:
        """The robot-loop policy JSON shape (robot_loop/domain/policy.py to_json): {"version", "trained_on",
        "hover_mm", "seat_mm", "default", "corrections": {kind or kind@level: {dx, dy, angle, press}}, "slopes"}.
        Keys use robot-loop block names where we know them (D2 yellow -> yellow_2x4, D7 khaki -> khaki_tall_2x4,
        `colours` maps our kind to the colour used); other kinds keep our names.  Our press is the extra mm the cup
        presses at the place on top of brickplan's 15 mm, which is how robot-loop's press is meant too."""
        colours = colours or {"D2": "yellow", "D7": "khaki"}

        def name(kind):
            return ROBOT_LOOP_KINDS.get((kind, colours.get(kind, "")), kind)

        def c(k: Correction, place: bool):
            return {"dx": round(k.dx, 2), "dy": round(k.dy, 2), "angle": round(k.dyaw, 2),
                    "press": round(k.press, 2) if place else 0.0}

        corr = {}
        for kind, k in self.picks.items():
            corr[name(kind)] = c(k, False)
        for key, k in self.places.items():
            kind, lvl = key.split("@")
            corr[f"{name(kind)}@{lvl}"] = c(k, True)
        return {"version": self.version, "trained_on": [f"buildloop:{s}" for s in self.sessions[-50:]],
                "hover_mm": 50.0, "seat_mm": 0.0, "default": {"dx": 0.0, "dy": 0.0, "angle": 0.0, "press": 0.0},
                "corrections": dict(sorted(corr.items())), "slopes": {}}

    def export_policy(self, path: Optional[str] = None) -> str:
        path = path or os.path.join(os.path.dirname(self.path or MEMORY_FILE), f"policy_v{self.version}.json")
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write(json.dumps(self.to_policy(), indent=2) + "\n")
        return path


# ------------------------------------------------------------------ the session's logs
SUMMARY_FIELDS = ["t", "task", "placement", "kind", "level", "brick_id", "attempt", "outcome", "err_xy", "err_yaw",
                  "err_top", "dx", "dy", "aim_dx", "aim_dy", "press", "secs", "action", "note"]


def _jd(o):
    if is_dataclass(o):
        return asdict(o)
    if isinstance(o, (set, tuple)):
        return list(o)
    if hasattr(o, "tolist"):
        return o.tolist()
    return str(o)


class Session:
    """runs/buildloop/<name>/: log.txt (plain words), steps.jsonl (everything), summary.csv, plans/."""

    def __init__(self, name: Optional[str] = None, root: Optional[str] = None, say=None, suffix: str = ""):
        self.root = root or ROOT
        if name is None:                     # unique: milliseconds, and a counter if that folder exists already
            t = time.time()
            base = time.strftime("%Y%m%d_%H%M%S", time.localtime(t)) + f"_{int(t * 1000) % 1000:03d}" + \
                (f"_{suffix}" if suffix else "")
            name, k = base, 1
            while os.path.exists(os.path.join(self.root, name)):
                k += 1
                name = f"{base}_{k}"
        self.name = name
        self.dir = os.path.join(self.root, self.name)
        self.plans = os.path.join(self.dir, "plans")
        os.makedirs(self.plans, exist_ok=True)
        self.log_path = os.path.join(self.dir, "log.txt")
        self.jsonl = os.path.join(self.dir, "steps.jsonl")
        self.csv = os.path.join(self.dir, "summary.csv")
        self._say = say

    def text(self, line: str, say: bool = True) -> None:
        with open(self.log_path, "a", encoding="utf-8") as f:
            f.write(time.strftime("%H:%M:%S ") + line + "\n")
        if say and self._say is not None:
            self._say(line)

    def event(self, kind: str, **data) -> None:
        rec = {"t": round(time.time(), 3), "kind": kind, **data}
        with open(self.jsonl, "a", encoding="utf-8") as f:
            f.write(json.dumps(rec, default=_jd) + "\n")

    def row(self, **data) -> None:
        new = not os.path.isfile(self.csv)
        with open(self.csv, "a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS, extrasaction="ignore")
            if new:
                w.writeheader()
            w.writerow({k: data.get(k, "") for k in SUMMARY_FIELDS} | {"t": time.strftime("%H:%M:%S")})

    def read_events(self) -> List[dict]:
        if not os.path.isfile(self.jsonl):
            return []
        with open(self.jsonl, encoding="utf-8") as f:
            return [json.loads(l) for l in f if l.strip()]
