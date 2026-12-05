"""A pretend brick cell for testing buildloop without the arm or the cameras (sim agent, 5 Dec).

SimCell holds where every brick really is, runs a brickplan plan file's moves against that, and answers
look() like the cameras would.  It never talks to a controller: plans are only expanded into their moves
(realarm/plan.py) and, if asked, checked by realarm/validate.py, the same check the dry run starts with.

    from buildloop.simworld import SimCell
    cell = SimCell(seed=1)                                  # robot error (6, -4, 1.5 deg) on by default
    cell.scatter([("D7", "khaki"), ("D7", "khaki"), ("D2", "yellow"), ("D2", "yellow")], seed=1)
    scene = cell.look()                                     # Eyes: a buildloop.types.Scene
    res = cell.run_plan(plan)                               # KitHands "sim" mode calls this (ExecResult)
    cell.park()

What the pretend cell does (plain words):
  * cup on over a brick: picked if the cup centre is on the flat top (within the grip tolerance) and the seal
    holds (chance from how central the cup is, `seal_p`); otherwise nothing comes up ("not_lifted").
  * carried bricks follow the cup and turn with the wrist; `drop_p` = chance a carried brick falls off.
  * cup off: the brick lands where the cup is, plus the robot's own error (`robot_err` dx, dy mm, dyaw deg,
    default (6, -4, 1.5)) plus noise (`noise_mm`, 1 mm).  On other bricks: within `self_align_mm` (4.75, from
    realcam/bricks.json) of a stud-grid pose it snaps down (seated); a bit further it sits on its studs, 6.8 mm
    too high ("not_seated"); badly off it tilts or falls off ("knocked" / "dropped").
  * a carried brick or the cup sweeping through a built brick knocks it a few mm (and whatever is on it);
    a cup driven more than 35 mm (the plunger's travel) into a brick's top is a "crash" event and shoves it.
  * pressing down on a not-seated brick (a plain move whose cup target is below its top, or press()) seats it
    if it is within `press_align_mm` (9) of a stud-grid pose; so does a place whose cup goes `seat_press_mm`
    (22.5, i.e. about 2 mm more than brickplan's usual 15 mm press) into the brick's top.

Eyes: mode "truth" (true poses plus a little noise, fast) or "pixels" (pictures of both pole cameras drawn
like realcam/synth.py, then the real realcam.find.find_bricks, through perception's PoleEyes when it is there).
"""
from __future__ import annotations

import copy
import json
import math
import os
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from realarm import brickplan as BP
from realarm import config as C
from realarm import plan as P

from .types import ExecResult, Scene, SeenBrick

# camera-like colours (BGR) for the pictures; khaki is the 5 Dec "tan" seen on camera A
SIM_BGR = {"khaki": (64, 113, 149), "tan": (64, 113, 149), "yellow": (25, 195, 235), "white": (188, 229, 253),
           "red": (40, 35, 200), "blue": (190, 90, 25), "green": (60, 170, 40)}
CUP_R = 21.0                       # cup lip 42 mm
PLUNGER_MM = 35.0                  # the cup's plunger gives this much; deeper = a crash


@dataclass
class SimBrick:
    id: str
    kind: str
    colour: str
    x: float
    y: float
    yaw: float
    base: float = 0.0              # bottom, mm above the sheet
    k: dict = field(default_factory=dict, repr=False)
    seated: bool = True            # studs in sockets (or flat on the sheet)
    tilt: float = 0.0              # degrees off level (0 = flat)
    state: str = "ok"              # ok | not_seated | tilted | fallen | dropped | held
    fixed: bool = False

    @property
    def L(self):
        return float(self.k["L"])

    @property
    def W(self):
        return float(self.k["W"])

    @property
    def H(self):
        return float(self.k["H"])

    @property
    def top(self):
        return self.base + self.H

    @property
    def stud_h(self):
        return float(self.k.get("stud_h", 0.0)) if self.k.get("studs") else 0.0

    def footprint(self, grow: float = 0.0):
        return BP.rect(self.x, self.y, self.yaw, self.L, self.W, grow)

    def bp(self) -> BP.Brick:
        return BP.Brick(self.id, self.kind, self.colour, self.x, self.y, self.yaw, self.base, self.k, self.fixed)

    def as_dict(self):
        return {"id": self.id, "kind": self.kind, "colour": self.colour, "x": round(self.x, 2), "y": round(self.y, 2),
                "yaw": round(self.yaw, 2), "base": round(self.base, 2), "top": round(self.top, 2),
                "seated": self.seated, "tilt": round(self.tilt, 1), "state": self.state}


def _rot(a_deg, v):
    return BP._rot(a_deg, v)


def _rect_dist(pt, poly) -> float:
    """0 inside the polygon, else the distance to its edge."""
    if BP._inside(pt, poly):
        return 0.0
    return min(BP.seg_dist(pt, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


class SimCell:
    """The pretend cell: true brick poses, the cup, and the rules above.  Implements Eyes.look() and the
    simulator KitHands uses (run_plan / park); execute(plan, label) also makes it usable as Hands directly."""

    def __init__(self, seed: int = 0, cfg=None, kinds: Optional[dict] = None,
                 robot_err: Tuple[float, float, float] = (6.0, -4.0, 1.5), noise_mm: float = 1.0,
                 noise_deg: float = 0.3, seal_p: float = 0.98, drop_p: float = 0.0,
                 self_align_mm: Optional[float] = None, rest_max_mm: float = 16.0, yaw_align_deg: float = 5.0,
                 press_align_mm: float = 9.0, seat_press_mm: float = 22.5, grip_tol_mm: Optional[float] = None, eyes: str = "truth",
                 eye_noise_mm: float = 0.6, eye_noise_deg: float = 0.4, hide_covered: Optional[bool] = None,
                 validate: bool = True, colour_names: Optional[Dict[str, str]] = None,
                 sheet_z: Optional[float] = None, pole_eyes_factory: Optional[Callable] = None,
                 forbid_real: bool = True):
        self.cfg = cfg or C.load()
        self.kinds = kinds or BP.load_kinds()
        self.tl = C.touch_limits(self.cfg)
        self.rng = np.random.default_rng(seed)
        self.seed = seed
        self.robot_err = tuple(float(v) for v in robot_err)
        self.noise_mm, self.noise_deg = float(noise_mm), float(noise_deg)
        self.seal_p, self.drop_p = float(seal_p), float(drop_p)
        self.self_align_mm = float(self_align_mm if self_align_mm is not None else self.kinds.get("self_align_mm", 4.75))
        self.rest_max_mm, self.yaw_align_deg = float(rest_max_mm), float(yaw_align_deg)
        self.press_align_mm = float(press_align_mm)
        self.seat_press_mm = float(seat_press_mm)   # plunger squeeze at a place that seats a brick on its studs
        self.grip_tol_mm = grip_tol_mm               # None: each kind's cup_room_mm
        self.eyes_mode = eyes
        self.eye_noise_mm, self.eye_noise_deg = float(eye_noise_mm), float(eye_noise_deg)
        self.hide_covered = True if hide_covered is None else bool(hide_covered)
        self.validate = bool(validate)
        self.colour_names = dict(colour_names or {})  # sim colour -> the name the Scene reports (e.g. khaki -> tan)
        self._s2r = None
        if sheet_z is None:                          # kit Z of the sheet surface, as the cameras' fit says
            try:
                sheet_z = self.s2r.plate_z - float(self.tl.get("real_z_offset", 0.0))
            except Exception:
                sheet_z = self.tl["pr21_z"]
        self.sheet_z = float(sheet_z)
        self.up = self.sheet_z - float(self.tl["pr21_z"])   # the sheet above PR[21] (tops are reported above PR[21])
        self.sign = float(self.kinds.get("wrist_sign", 1.0))
        self.pole_eyes_factory = pole_eyes_factory
        self.bricks: List[SimBrick] = []
        self.held: Optional[SimBrick] = None
        self._held_rel = (0.0, 0.0, 0.0, 0.0)        # brick centre - cup (at grip wrist), yaw - wrist, top - cup tip
        self._grip_wrist = 0.0
        self._drop_armed = False
        hp = self._home()
        self.cup = [hp[0], hp[1], hp[2], 0.0]        # x, y, h above the sheet, wrist (R[15])
        self.vacuum = False
        self.events: List[dict] = []
        self.runs: List[dict] = []
        self.looks = 0
        self.n_plans = 0
        self._pole_eyes = None

    # ------------------------------------------------------------------ setting up a world
    def _home(self):
        """The park spot (scripts/PARK_CLEAR_T1: off the +X side of the sheet, 300 mm up), as sheet heights."""
        xy = getattr(BP, "PARK_XY", (120.0, 440.0))
        h = float(getattr(BP, "PARK_H", 300.0)) + float(self.tl["pr21_z"]) - self.sheet_z
        return float(xy[0]), float(xy[1]), h

    def add(self, kind: str, colour: str, x: float, y: float, yaw: float = 0.0, base: float = 0.0,
            id: Optional[str] = None) -> SimBrick:
        k = self.kinds["kinds"][kind]
        if id is None:
            n = sum(1 for b in self.bricks if b.kind == kind and b.colour == colour) + 1
            id = f"{colour}_{kind}_{n}"
        b = SimBrick(id, kind, colour, float(x), float(y), float(yaw), float(base), k)
        self.bricks.append(b)
        return b

    def get(self, bid: str) -> SimBrick:
        for b in self.bricks:
            if b.id == bid:
                return b
        raise KeyError(bid)

    @property
    def s2r(self):
        if self._s2r is None:
            from realcam.calib import Sheet2Robot
            with open(os.path.join(C.ROOT, "realcam", "sheet2robot.json"), encoding="utf-8") as f:
                self._s2r = Sheet2Robot(json.load(f))
        return self._s2r

    def free_area(self, margin: float = 12.0) -> Tuple[float, float, float, float]:
        """Robot X/Y range that is on the A3 sheet AND inside TOUCH's box (minus a margin)."""
        from realcam.sheet import SHEET_H, SHEET_W
        cs = [self.s2r.to_robot(sx, sy) for sx, sy in ((0, 0), (SHEET_W, 0), (0, SHEET_H), (SHEET_W, SHEET_H))]
        bx, by = self.tl["box"]["x"], self.tl["box"]["y"]
        x0 = max(min(c[0] for c in cs), bx[0]) + margin
        x1 = min(max(c[0] for c in cs), bx[1]) - margin
        y0 = max(min(c[1] for c in cs), by[0]) + margin
        y1 = min(max(c[1] for c in cs), by[1]) - margin
        return x0, x1, y0, y1

    def scatter(self, kinds_colours: Sequence[Tuple[str, str]], seed: Optional[int] = None,
                avoid: Optional[Sequence] = None, keep_clear: Tuple[float, float] = (76.0, 44.0), gap: float = 14.0,
                yaws: Sequence[float] = (0.0, 90.0, 10.0, -10.0, 80.0, -80.0), tries: int = 20000) -> List[SimBrick]:
        """Put bricks [(kind, colour), ...] on free spots on the sheet inside TOUCH's box, gap mm apart, clear of
        the `keep_clear` half-sizes (X, Y mm) round PR[21] (where builds start) and of `avoid` rectangles
        [(x, y, yaw, L, W), ...]."""
        base_seed = self.seed if seed is None else seed
        for attempt in range(25):
            rng = np.random.default_rng([int(base_seed), attempt])
            before = list(self.bricks)
            try:
                return self._scatter_once(kinds_colours, rng, avoid, keep_clear, gap, yaws, tries)
            except RuntimeError as e:
                self.bricks = before
                err = e
        raise err

    def _scatter_once(self, kinds_colours, rng, avoid, keep_clear, gap, yaws, tries) -> List[SimBrick]:
        x0, x1, y0, y1 = self.free_area()
        cx, cy = self.tl["pr21_xy"]
        keep = [BP.rect(cx, cy, 0.0, 2 * keep_clear[0], 2 * keep_clear[1])] if keep_clear else []
        for a in (avoid or []):
            keep.append(BP.rect(*a) if len(a) == 5 else a)
        out = []
        for kind, colour in kinds_colours:
            k = self.kinds["kinds"][kind]
            L, W = float(k["L"]), float(k["W"])
            cands = [(float(x), float(y), float(a)) for x in np.arange(x0, x1, 9.0) for y in np.arange(y0, y1, 9.0)
                     for a in yaws]
            corners = [(x0, y0), (x0, y1), (x1, y0), (x1, y1)]
            jit = rng.uniform(0, 60.0, len(cands))
            # pack from the corners and edges inwards (random among near-equals), so four or five bricks fit
            key = [min(min(abs(c[0] - x0), abs(c[0] - x1)), min(abs(c[1] - y0), abs(c[1] - y1))) +
                   0.3 * min(math.hypot(c[0] - a, c[1] - b) for a, b in corners) + j for c, j in zip(cands, jit)]
            order = np.argsort(key)[:tries]
            ok = False
            for i in order:
                x, y, yaw = cands[i]
                yaw += float(rng.uniform(-4, 4))
                fp = BP.rect(x, y, yaw, L, W)
                if any(not (x0 <= px <= x1 and y0 <= py <= y1) for px, py in fp):
                    continue
                if any(BP.overlap_area(fp, r) > 0.0 for r in keep):
                    continue
                if any(BP.overlap_area(BP.rect(x, y, yaw, L, W, gap / 2), o.footprint(gap / 2)) > 0.0
                       for o in self.bricks):
                    continue
                out.append(self.add(kind, colour, x, y, yaw))
                ok = True
                break
            if not ok:
                raise RuntimeError(f"no free spot on the sheet for a {colour} {kind} (sheet too full)")
        return out

    def snapshot(self) -> List[dict]:
        return [b.as_dict() for b in self.bricks]

    # ------------------------------------------------------------------ geometry helpers
    def _under(self, fp, ignore=()) -> Tuple[float, List[SimBrick]]:
        """The highest top under footprint fp that holds it up, and the bricks there."""
        a = BP._area(fp)
        top, sup = 0.0, []
        for o in self.bricks:
            if o in ignore or o is self.held:
                continue
            if BP.overlap_area(fp, o.footprint()) < 0.15 * a:     # a corner overlap is a clash, not a support
                continue
            t = o.top
            if t > top + 0.5:
                top, sup = t, [o]
            elif abs(t - top) <= 0.5:
                sup.append(o)
        return top, sup

    def _above(self, b: SimBrick) -> List[SimBrick]:
        """Bricks resting on b (and on those, ...)."""
        out, todo = [], [b]
        while todo:
            cur = todo.pop()
            for o in self.bricks:
                if o is cur or o in out or o is self.held or o is b:
                    continue
                if o.base >= cur.top - 0.5 and o.base <= cur.top + cur.stud_h + 1.0 \
                        and BP.overlap_area(o.footprint(), cur.footprint()) > 1.0:
                    out.append(o)
                    todo.append(o)
        return out

    def stud_pose(self, b: SimBrick, sup: SimBrick, x: float, y: float, yaw: float):
        """The nearest pose on sup's stud grid for brick b near (x, y, yaw): (x, y, yaw, offset_mm) or None."""
        if not sup.k.get("studs"):
            return None
        u, v = _rot(-sup.yaw, (x - sup.x, y - sup.y))
        r = BP.wrap(yaw - sup.yaw, 360.0)
        best = None
        for rs in (round(r / 90.0) * 90.0,):
            dyaw = r - rs
            for gu in np.arange(round(u / 16.0) * 16.0 - 48.0, round(u / 16.0) * 16.0 + 48.1, 16.0):
                for gv in np.arange(round(v / 16.0) * 16.0 - 32.0, round(v / 16.0) * 16.0 + 32.1, 16.0):
                    dx, dy = _rot(sup.yaw, (float(gu), float(gv)))
                    probe = BP.Brick(b.id, b.kind, b.colour, sup.x + dx, sup.y + dy, sup.yaw + rs, sup.top, b.k)
                    if not BP.stud_check(probe, sup.bp())["ok"]:
                        continue
                    d = math.hypot(gu - u, gv - v)
                    d_eff = math.hypot(d, b.L / 2.0 * math.radians(abs(dyaw)))
                    if best is None or d_eff < best[3]:
                        best = (sup.x + dx, sup.y + dy, sup.yaw + rs, d_eff, abs(dyaw))
        return best

    def _push_clear(self, o: SimBrick, fp_hit, away_from: Tuple[float, float], direction=None) -> float:
        """Knock brick o out of footprint fp_hit (and a few mm more); bricks on o go with it.  Returns mm moved."""
        if o.fixed:
            return 0.0
        if direction is None:
            dx, dy = o.x - away_from[0], o.y - away_from[1]
        else:
            dx, dy = direction
        n = math.hypot(dx, dy) or 1.0
        dx, dy = dx / n, dy / n
        riders = self._above(o)
        moved = 0.0
        for _ in range(60):
            if BP.overlap_area(o.footprint(), fp_hit) <= 0.5:
                break
            moved += 1.0
            o.x += dx
            o.y += dy
        extra = float(self.rng.uniform(1.0, 4.0))
        o.x += dx * extra
        o.y += dy * extra
        moved += extra
        dyaw = float(self.rng.uniform(-4.0, 4.0))
        o.yaw += dyaw
        for r in riders:
            r.x += dx * moved
            r.y += dy * moved
        if o.base > 0.5:                      # off its studs: does it still sit on what was under it?
            self._resettle(o, knocked=True)
        else:
            o.state = "ok" if o.state in ("ok", "not_seated") and o.tilt == 0 else o.state
        self._event("knocked", o.id, moved_mm=round(moved, 1), dyaw=round(dyaw, 1))
        return moved

    def _resettle(self, o: SimBrick, knocked: bool = False):
        """A brick that was moved off its spot on other bricks: re-seat, sit on studs, tilt or fall."""
        fp = o.footprint()
        top, sup = self._under(fp, ignore=(o,) + tuple(self._above(o)))
        if not sup:
            o.base, o.seated, o.tilt = 0.0, True, 0.0
            o.state = "fallen" if knocked else "ok"
            return
        main = max(sup, key=lambda s: BP.overlap_area(fp, s.footprint()))
        share = min(1.0, sum(BP.overlap_area(fp, s.footprint()) for s in sup) / (o.L * o.W))
        sp = self.stud_pose(o, main, o.x, o.y, o.yaw)
        if sp is not None and sp[3] <= 0.5:
            o.base, o.seated, o.tilt, o.state = main.top, True, 0.0, "ok"
        elif share >= 0.5:
            o.base, o.seated, o.tilt, o.state = main.top + main.stud_h, False, 6.0, "tilted"
        else:
            self._fall(o, away_from=(main.x, main.y))

    def _fall(self, o: SimBrick, away_from):
        dx, dy = o.x - away_from[0], o.y - away_from[1]
        n = math.hypot(dx, dy) or 1.0
        s = o.L / 3.0 + float(self.rng.uniform(0, 20))
        o.x += dx / n * s
        o.y += dy / n * s
        o.yaw += float(self.rng.uniform(-25, 25))
        top, sup = self._under(o.footprint(), ignore=(o,))
        o.base = top
        o.seated, o.tilt, o.state = False, float(self.rng.uniform(10, 30)), "fallen"
        self._event("fell", o.id, x=round(o.x, 1), y=round(o.y, 1))

    def _event(self, what: str, brick: str = "", **kw):
        e = {"what": what, "brick": brick, "plan": self.n_plans, **kw}
        self.events.append(e)
        self._run_events.append(e) if hasattr(self, "_run_events") else None

    # ------------------------------------------------------------------ the arm
    def _carry_pose(self):
        """Where the held brick really is now (x, y, yaw, bottom): it follows the cup and turns with the wrist,
        plus the robot's systematic error (robot_err), which shows wherever a brick is carried."""
        rx, ry, ryaw, dz = self._held_rel
        turn = (self.cup[3] - self._grip_wrist) * self.sign
        ox, oy = _rot(turn, (rx, ry))
        ex, ey, eyaw = self.robot_err
        top = self.cup[2] + dz
        return (self.cup[0] + ox + ex, self.cup[1] + oy + ey, self.cup[3] * self.sign + ryaw + eyaw,
                top - self.held.H)

    def _move(self, tx: float, ty: float, th: float, wrist: float, label: str = ""):
        x0, y0, h0, w0 = self.cup
        dist = math.hypot(tx - x0, ty - y0)
        dz = th - h0
        n = int(max(1, math.ceil(max(dist, abs(dz)) / 4.0)))
        horizontal = dist > 0.5
        hit = set()
        for i in range(1, n + 1):
            s = i / n
            self.cup = [x0 + s * (tx - x0), y0 + s * (ty - y0), h0 + s * dz, w0 + s * (wrist - w0)]
            if self.held is not None:
                if self._drop_armed and horizontal and s >= self._drop_at:
                    self._drop_held()
                    continue
                cx, cy, cyaw, bot = self._carry_pose()
                self.held.x, self.held.y, self.held.yaw, self.held.base = cx, cy, cyaw, bot
                fp = self.held.footprint()
                for o in self.bricks:
                    if o is self.held or o.id in hit or o.fixed:
                        continue
                    # sideways: the carried brick's bottom must clear the other's studs; straight down: it only
                    # hits a brick it goes more than 5 mm into (landing on a top is a landing: the plunger gives)
                    if horizontal and bot >= o.top + o.stud_h - 0.5:
                        continue
                    if not horizontal and bot >= o.top - 5.0:
                        continue
                    if self.held.top <= o.base + 0.5:
                        continue
                    if BP.overlap_area(fp, o.footprint()) <= 2.0:
                        continue
                    hit.add(o.id)
                    self._push_clear(o, self.held.footprint(1.0), (cx, cy),
                                     direction=(tx - x0, ty - y0) if horizontal else None)
            else:
                cx, cy, h = self.cup[0], self.cup[1], self.cup[2]
                for o in self.bricks:
                    if o.id in hit or o.fixed or h >= o.top - 1.0:
                        continue
                    fp = o.footprint()
                    d = _rect_dist((cx, cy), fp)
                    if d >= CUP_R:
                        continue
                    if d == 0.0 and not horizontal:
                        if h >= o.top - PLUNGER_MM:
                            continue                   # the cup pressing on a top face: see _press
                        # the plunger has bottomed out: the arm drives the cup into the brick
                        hit.add(o.id)
                        self._event("crash", o.id, depth_mm=round(o.top - h, 1))
                        disk = BP.rect(cx, cy, 0.0, 2 * CUP_R, 2 * CUP_R)
                        a = float(self.rng.uniform(0, 2 * math.pi))
                        self._push_clear(o, disk, (cx, cy), direction=(math.cos(a), math.sin(a)))
                        continue
                    if d == 0.0 and horizontal and h >= o.top - 3.0:
                        continue
                    hit.add(o.id)
                    disk = BP.rect(cx, cy, 0.0, 2 * CUP_R, 2 * CUP_R)
                    self._push_clear(o, disk, (cx, cy), direction=(tx - x0, ty - y0) if horizontal else None)
        self.cup = [tx, ty, th, wrist]

    def _target_brick(self, cx, cy, h) -> Optional[SimBrick]:
        """The topmost brick whose top face is under the cup centre (and within reach of the cup's plunger)."""
        best = None
        for o in self.bricks:
            if o is self.held or o.fixed:
                continue
            if not BP._inside((cx, cy), o.footprint()):
                continue
            if best is None or o.top > best.top:
                best = o
        if best is None or h > best.top + 3.0 or h < best.top - PLUNGER_MM - 1.0:
            return None
        return best

    def grip_quality(self, b: SimBrick, cx: float, cy: float) -> Tuple[float, float]:
        """(seal chance, cup offset mm) for the cup centre at (cx, cy) on brick b's top."""
        u, v = _rot(-b.yaw, (cx - b.x, cy - b.y))
        off = math.hypot(u, v)
        room = float(self.grip_tol_mm if self.grip_tol_mm is not None else b.k.get("cup_room_mm", 10.0))
        if abs(u) > b.L / 2.0 - 4.0 or abs(v) > b.W / 2.0 - 4.0:
            return 0.0, off                                   # the cup hangs over the edge
        if off <= room:
            return self.seal_p * (1.0 - 0.15 * (off / max(room, 1e-6)) ** 2), off
        return 0.25 * self.seal_p, off                        # cup on the studs: leaks most of the time

    def _cup_on(self):
        self.vacuum = True
        if self.held is not None:
            return
        cx, cy, h, wr = self.cup
        b = self._target_brick(cx, cy, h)
        if b is None:
            self._event("not_lifted", "", why="no brick under the cup", x=round(cx, 1), y=round(cy, 1), h=round(h, 1))
            return
        if self._above(b):
            self._event("not_lifted", b.id, why="another brick is on top of it")
            return
        p, off = self.grip_quality(b, cx, cy)
        if self.rng.random() >= p:
            self._event("not_lifted", b.id, why=f"the seal did not hold (cup {off:.1f} mm off centre)", off_mm=round(off, 1))
            return
        self.held = b
        self._grip_wrist = wr
        dz = min(35.0, max(0.0, b.top - h))
        self._held_rel = (b.x - cx, b.y - cy, b.yaw - wr * self.sign, dz)
        b.state, b.seated, b.tilt = "held", False, 0.0
        self._drop_armed = bool(self.rng.random() < self.drop_p)
        self._drop_at = float(self.rng.uniform(0.2, 0.9))
        self._event("picked", b.id, off_mm=round(off, 1), seal_p=round(p, 3))

    def _drop_held(self):
        b = self.held
        self.held = None
        self._drop_armed = False
        b.x += float(self.rng.normal(0, 8))
        b.y += float(self.rng.normal(0, 8))
        b.yaw += float(self.rng.uniform(-30, 30))
        fp = b.footprint()
        for o in self.bricks:                                  # it lands on / against whatever is under it
            if o is not b and BP.overlap_area(fp, o.footprint()) > 2.0 and o.top > 0.5:
                self._push_clear(o, fp, (b.x, b.y))
        top, _ = self._under(b.footprint(), ignore=(b,))
        b.base, b.seated, b.tilt, b.state = top, False, float(self.rng.uniform(0, 20)), "dropped"
        self._event("dropped", b.id, x=round(b.x, 1), y=round(b.y, 1))

    def _cup_off(self):
        self.vacuum = False
        b = self.held
        if b is None:
            return
        cx, cy, cyaw, bot = self._carry_pose()          # robot_err is already in the carried pose
        self.held = None
        x = cx + float(self.rng.normal(0, self.noise_mm))
        y = cy + float(self.rng.normal(0, self.noise_mm))
        yaw = cyaw + float(self.rng.normal(0, self.noise_deg))
        b.x, b.y, b.yaw = x, y, yaw
        self._land(b, bot)
        # the cup is still down on it: a deeper press than usual (plunger squeezed past seat_press_mm) pushes a
        # brick that is sitting on its studs down into place
        if b.state == "not_seated" and b.top - self.cup[2] >= self.seat_press_mm:
            self.press(b.id)

    def _land(self, b: SimBrick, bot: float):
        fp = b.footprint()
        top, sup = self._under(fp, ignore=(b,))
        if bot > top + 40.0:
            b.base, b.state, b.seated, b.tilt = top, "dropped", False, float(self.rng.uniform(5, 20))
            self._event("dropped", b.id, why=f"let go {bot - top:.0f} mm above what is under it")
            return
        # a neighbour poking into the spot it lands in gets pushed
        for o in self.bricks:
            if o is b or o in sup or o.fixed:
                continue
            if o.top > top + 0.5 and o.base < top + b.H - 0.5 and BP.overlap_area(fp, o.footprint()) > 2.0:
                self._push_clear(o, fp, (b.x, b.y))
        if not sup:
            b.base, b.seated, b.tilt, b.state = 0.0, True, 0.0, "ok"
            self._event("placed", b.id, x=round(b.x, 1), y=round(b.y, 1), yaw=round(b.yaw, 1), on="sheet")
            return
        main = max(sup, key=lambda s: BP.overlap_area(fp, s.footprint()))
        share = min(1.0, sum(BP.overlap_area(fp, s.footprint()) for s in sup) / (b.L * b.W))
        sp = self.stud_pose(b, main, b.x, b.y, b.yaw)
        if sp is None:                                          # no studs: it just rests on the flat top
            b.base, b.seated, b.tilt = main.top, share >= 0.5, 0.0
            b.state = "ok" if share >= 0.5 else "tilted"
            self._event("placed", b.id, on=main.id, studs="none")
            return
        sx, sy, syaw, d, dyaw = sp
        # stable on its supports: half of it on them, or bridging two of them (an arch's lintel), or its centre
        # over one of them
        stable = share >= 0.5 or (len(sup) >= 2 and share >= 0.3) or \
            any(BP._inside((b.x, b.y), s.footprint()) for s in sup)
        if d <= self.self_align_mm and dyaw <= self.yaw_align_deg:
            b.x, b.y, b.yaw, b.base = sx, sy, syaw, main.top
            b.seated, b.tilt, b.state = True, 0.0, "ok"
            self._event("placed", b.id, on=main.id, snapped_mm=round(d, 2))
        elif stable and d <= self.rest_max_mm:
            b.base, b.seated, b.tilt, b.state = main.top + main.stud_h, False, 2.0, "not_seated"
            self._event("not_seated", b.id, on=main.id, off_grid_mm=round(d, 2))
        elif stable or share >= 0.35:
            b.base, b.seated, b.tilt, b.state = main.top + main.stud_h, False, 8.0, "tilted"
            self._event("tilted", b.id, on=main.id, off_grid_mm=round(d, 2))
        else:
            b.base = main.top
            self._fall(b, (main.x, main.y))

    def _press(self, h: float):
        """A plain downward move ended with the cup below a brick's top: push it down onto its studs."""
        cx, cy = self.cup[0], self.cup[1]
        b = None
        for o in self.bricks:
            if o is self.held or not BP._inside((cx, cy), o.footprint()):
                continue
            if b is None or o.top > b.top:
                b = o
        if b is None or h > b.top - 2.0:
            return
        self.press(b.id)

    def press(self, bid: str) -> bool:
        """Push a not-seated brick down: it seats if it is within press_align_mm of a stud-grid pose."""
        b = self.get(bid)
        if b.seated and b.state == "ok":
            return True
        fp = b.footprint()
        top, sup = self._under(fp, ignore=(b,))
        if not sup:
            b.base, b.seated, b.tilt, b.state = 0.0, True, 0.0, "ok"
            self._event("pressed", b.id, seated=True, on="sheet")
            return True
        main = max(sup, key=lambda s: BP.overlap_area(fp, s.footprint()))
        sp = self.stud_pose(b, main, b.x, b.y, b.yaw)
        if sp is None or (sp[3] <= self.press_align_mm and sp[4] <= self.yaw_align_deg * 1.5):
            if sp is not None:
                b.x, b.y, b.yaw = sp[0], sp[1], sp[2]
            b.base, b.seated, b.tilt, b.state = main.top, True, 0.0, "ok"
            self._event("pressed", b.id, seated=True, on=main.id)
            return True
        self._event("pressed", b.id, seated=False, off_grid_mm=round(sp[3], 1))
        return False

    # ------------------------------------------------------------------ plans
    def _rows(self, plan: dict) -> Tuple[list, List[str]]:
        norm = P.normalise(plan, self.cfg["realarm"])
        if norm["problems"]:
            return [], [f"plan: {p}" for p in norm["problems"]]
        if self.validate:
            from realarm.validate import validate
            rep = validate(plan, self.cfg)
            if not rep["ok"]:
                return [], rep["problems"]
            return rep["prims"], []
        prims = P.expand(norm["steps"], self.cfg, z_cap=None, fixed_wpr=self.tl["pr21_wpr"],
                         yaw_on_fixed=bool(self.tl.get("v2")))
        return [p.to_dict() for p in prims], []

    def run_plan(self, plan, label: str = "") -> ExecResult:
        """Run a plan file's steps (a dict or a path) against the true world.  The pretend cell only: nothing is
        sent to any controller.  ok=False only when the plan is refused before anything moves (as TOUCH or the
        dry run would refuse it); what happened to the bricks is in self.events (and is for the eyes to find)."""
        t0 = time.monotonic()
        path = ""
        if isinstance(plan, (str, os.PathLike)):
            path = str(plan)
            plan = P.load(path)
        self.n_plans += 1
        self._run_events = []
        rows, probs = self._rows(plan)
        if probs:
            self._event("refused", "", problems=probs[:4])
            ev = self._run_events
            del self._run_events
            self.runs.append({"label": label, "ok": False, "events": ev})
            return ExecResult(False, 2, "the plan was refused before anything moved: " + "; ".join(probs[:3]),
                              plan_path=path, secs=round(time.monotonic() - t0, 3))
        b = self.tl["box"]
        r0 = self.tl["pr21_wpr"][2]
        for r in rows:
            if r["kind"] == "move" and r.get("pose") is not None:
                X, Y, Z = r["pose"][:3]
                h = Z - self.tl["pr21_z"]
                if not (b["x"][0] <= X <= b["x"][1] and b["y"][0] <= Y <= b["y"][1]) or \
                        not (self.tl["r13_min"] - 0.5 <= h <= self.tl["r13_max"] + 0.5):
                    self._event("refused", "", why=f"({X:.0f}, {Y:.0f}, R[13] {h:.0f}) is outside TOUCH's box")
                    ev = self._run_events
                    del self._run_events
                    self.runs.append({"label": label, "ok": False, "events": ev})
                    return ExecResult(False, 9, f"TOUCH would refuse a move to ({X:.0f}, {Y:.0f}) at R[13] {h:.0f} "
                                                f"(outside its box): nothing moved", plan_path=path)
        n_moves = 0
        for r in rows:
            k = r["kind"]
            if k == "move":
                X, Y, Z = r["pose"][:3]
                wrist = BP.wrap(r["pose"][5] - r0, 360.0)
                h = Z - self.sheet_z
                self._move(X, Y, h, wrist, r.get("label", ""))
                n_moves += 1
                if self.held is None and not self.vacuum:
                    self._press(h)
            elif k == "vacuum":
                if r.get("vacuum"):
                    self._cup_on()
                else:
                    self._cup_off()
        if self.held is not None and not self.vacuum:
            self._cup_off()
        ev = self._run_events
        del self._run_events
        self.runs.append({"label": label, "ok": True, "events": ev})
        summ = ", ".join(f"{e['what']} {e['brick']}".strip() for e in ev) or "nothing happened to any brick"
        return ExecResult(True, 0, f"pretend cell ran {n_moves} moves: {summ}", plan_path=path,
                          secs=round(time.monotonic() - t0, 3))

    def execute(self, plan, label: str = "") -> ExecResult:
        """Hands.execute, for tests that use the cell as the hands directly."""
        return self.run_plan(plan, label)

    def park(self) -> ExecResult:
        """Cup straight up, then across to the park spot clear of the cameras (like brickplan.park_steps)."""
        hx, hy, hh = self._home()
        self._run_events = []
        h_up = max(hh, self.cup[2])
        self._move(self.cup[0], self.cup[1], h_up, self.cup[3])
        self._move(hx, hy, h_up, 0.0)
        del self._run_events
        return ExecResult(True, 0, "parked (pretend cell)")

    # ------------------------------------------------------------------ eyes
    def visible(self) -> List[SimBrick]:
        """Bricks the pole cameras could see from above (a brick fully under another is hidden)."""
        out = []
        for b in self.bricks:
            if b is self.held:
                continue
            if self.hide_covered:
                cover = sum(BP.overlap_area(b.footprint(), o.footprint()) for o in self.bricks
                            if o is not b and o is not self.held and o.base >= b.top - 0.5)
                if cover > 0.85 * b.L * b.W:
                    continue
            out.append(b)
        return out

    def _name(self, colour: str) -> str:
        return self.colour_names.get(colour, colour)

    def look(self, why: str = "") -> Scene:
        self.looks += 1
        if self.eyes_mode == "pixels":
            return self._look_pixels(why)
        return self._look_truth(why)

    def _look_truth(self, why: str = "") -> Scene:
        seen = []
        for b in self.visible():
            sym = float(b.k.get("sym_deg", 180.0))
            n = self.eye_noise_mm
            top = b.base + b.H * math.cos(math.radians(b.tilt)) + b.W / 2.0 * math.sin(math.radians(b.tilt))
            flags = []                                 # the cameras only see poses: no hints about seating
            seen.append(SeenBrick(id=b.id, kind=b.kind, colour=self._name(b.colour),
                                  x=round(b.x + float(self.rng.normal(0, n)), 2),
                                  y=round(b.y + float(self.rng.normal(0, n)), 2),
                                  yaw=round(BP.wrap(b.yaw + float(self.rng.normal(0, self.eye_noise_deg)), sym), 2),
                                  top=round(top + self.up + float(self.rng.normal(0, n * 0.5)), 2), conf=0.95, cams=2,
                                  disagree_mm=round(abs(float(self.rng.normal(0, 1.0))), 2), flags=tuple(flags)))
        return Scene(bricks=tuple(seen), grid=None, t=time.time(),
                     health={"source": "simworld truth", "why": why, "look": self.looks, "markers": {"A": 24, "B": 24},
                             "cams": ["A", "B"], "s2r": self.s2r.d, "sheet_above_pr21": round(self.up, 3),
                             "n_bricks": len(seen)}, warnings=())

    # ---------------------------------------------------- pictures (realcam/synth.py style) and the real find
    def cam_models(self) -> Dict[str, dict]:
        """Camera models for the two synthetic pole cameras (as realcam would locate them from the sheet)."""
        if getattr(self, "_models", None) is None:
            from realcam.geometry import c920_estimate
            from realcam.synth import pole_camera
            K = np.array(c920_estimate()["K"])
            self._models = {}
            for cam in "AB":
                R, t = pole_camera(cam)
                self._models[cam] = {"K": K, "dist": np.zeros(5), "R": R, "t": t}
        return self._models

    def _render(self, cam: str, seed: int = 0, noise: float = 2.0, size=(1920, 1080)) -> np.ndarray:
        import cv2
        from realcam.geometry import box_corners, project
        from realcam.synth import render
        m = self.cam_models()[cam]
        R, t, K = m["R"], m["t"], m["K"]
        img = render(R, t, [], size=size, K=K, noise=0.0, seed=seed)
        C_ = -R.T @ t
        s2r = self.s2r
        phi = math.degrees(s2r.phi)
        faces = [(0, 1, 2, 3, "top", 1.0), (4, 5, 1, 0, "s", 0.7), (5, 6, 2, 1, "s", 0.6),
                 (6, 7, 3, 2, "s", 0.75), (7, 4, 0, 3, "s", 0.55)]
        polys = []
        for b in self.bricks:
            if b is self.held:
                continue
            sx, sy = s2r.to_sheet(b.x, b.y)
            syaw = phi - b.yaw
            P_ = box_corners(sx, sy, syaw, b.L, b.W, b.H)
            P_[:, 2] -= b.base
            if b.tilt > 0.5:                       # lean: raise one long side
                a = math.radians(syaw)
                ny = np.array([-math.sin(a), math.cos(a)])
                for i in range(8):
                    side = float(np.dot(P_[i, :2] - [sx, sy], ny))
                    if side > 0:
                        P_[i, 2] -= side * math.tan(math.radians(b.tilt))
            centre = np.array([sx, sy, -(b.base + b.H / 2)])
            uv = project(P_, K, np.zeros(5), R, t)
            base_col = SIM_BGR.get(b.colour, SIM_BGR["white"])
            for f in faces:
                idx = list(f[:4])
                fc = P_[idx].mean(0)
                if np.dot(fc - centre, C_ - fc) <= 0:
                    continue
                col = tuple(int(v * f[5]) for v in base_col)
                polys.append((float(np.linalg.norm(fc - C_)), uv[idx], col))
        for _, poly, col in sorted(polys, key=lambda p: -p[0]):
            cv2.fillConvexPoly(img, np.round(poly * 16).astype(np.int32), col, cv2.LINE_AA, 4)
        if noise > 0:
            rng = np.random.default_rng(seed)
            img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
        return cv2.GaussianBlur(img, (3, 3), 0.7)

    def frames(self) -> Dict[str, np.ndarray]:
        """Pictures from both pole cameras of the cell as it is now (the cup parked out of view)."""
        s = int(self.rng.integers(0, 1 << 30))
        return {cam: self._render(cam, seed=s + i) for i, cam in enumerate("AB")}

    def find_cfg(self) -> dict:
        """bricks.json for find, with perception's extra colours (colours_buildloop) and yellow / khaki on."""
        cfg = copy.deepcopy(self.kinds)
        extra = {k: v for k, v in (cfg.get("colours_buildloop") or {}).items() if not k.startswith("_")}
        cfg["colours"].update(extra)
        if "yellow" not in cfg["colours"]:
            cfg["colours"]["yellow"] = [[22, 34, 120, 255, 150, 255]]
        on = list(cfg.get("colours_on", ["tan"]))
        for c in cfg["colours"]:
            if not c.startswith("_") and c != "white" and c not in on and isinstance(cfg["colours"][c], list):
                on.append(c)
        cfg["colours_on"] = on
        for kname, k in cfg["kinds"].items():
            cs = list(k.get("colours", []))
            for c in on:
                if c not in cs:
                    cs.append(c)
            k["colours"] = cs
        return cfg

    def _look_pixels(self, why: str = "") -> Scene:
        factory = self.pole_eyes_factory
        if factory is None:
            try:
                from . import scene as _scene          # perception's PoleEyes, if it is there
                factory = getattr(_scene, "PoleEyes", None)
            except Exception:
                factory = None
        if factory is not None and self._pole_eyes is None:
            try:
                self._pole_eyes = self._make_pole_eyes(factory)
            except Exception as e:                    # fall back to running find directly
                self._pole_eyes = False
                self._pole_eyes_error = repr(e)
        if self._pole_eyes:
            return self._pole_eyes.look(why)
        return self.find_scene(why)

    def _make_pole_eyes(self, factory):
        import inspect
        params = inspect.signature(factory).parameters
        kw = {}
        if "frames_fn" in params:
            kw["frames_fn"] = self.frames
        if "models_fn" in params:
            kw["models_fn"] = lambda frames: self.cam_models()
        if "s2r" in params:
            kw["s2r"] = self.s2r
        if "save_images" in params:
            kw["save_images"] = False
        return factory(**kw)

    def find_scene(self, why: str = "") -> Scene:
        """Pictures -> realcam.find.find_bricks -> Scene (used when perception's PoleEyes is not there)."""
        from realcam.find import find_bricks
        cfg = self.find_cfg()
        res = find_bricks(self.frames(), self.cam_models(), cfg, self.s2r, colours_on=cfg["colours_on"])
        out = []
        for b in res["bricks"]:
            if "x" not in b:
                continue
            top = float(b["height"]) if b.get("height") is not None else float(b["H"])
            out.append(SeenBrick(id=b["id"], kind=b["kind"], colour=self._name(b["colour"]), x=float(b["x"]),
                                 y=float(b["y"]), yaw=float(b["yaw"]), top=top, conf=float(b["confidence"]),
                                 cams=int(b["n_cams"]), disagree_mm=float(b.get("disagree_mm", 0.0)),
                                 flags=tuple(b.get("flags", []))))
        return Scene(bricks=tuple(out), t=time.time(), health={"source": "simworld pixels + realcam find", "why": why,
                                                               "s2r": self.s2r.d, "sheet_above_pr21": round(self.up, 3)},
                     warnings=tuple(res.get("warnings", [])))

    # ------------------------------------------------------------------ for tests
    def placed_error(self, bid: str, x: float, y: float, yaw: Optional[float] = None) -> float:
        b = self.get(bid)
        return math.hypot(b.x - x, b.y - y)

    def events_of(self, what: str) -> List[dict]:
        return [e for e in self.events if e["what"] == what]
