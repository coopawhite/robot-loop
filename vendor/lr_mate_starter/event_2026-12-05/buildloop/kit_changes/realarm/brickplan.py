"""Brick plans (5 Dec): pick a brick, turn it with the wrist (TOUCH2 R[15]), put it down at a pose, stack it on
another brick on the 32 mm stud grid, or build a small list of placements.  Writes ordinary realarm plan files
(realarm/plan.py), so `python -m realarm dryrun` and the real run treat them like any other plan.

    from realarm import brickplan as BP
    w = BP.World.from_find(find_json, cfg)
    plan = BP.plan_rotate(w, "tan_D2_1", 90)            # or plan_move / plan_stack / plan_tower / plan_build
    # plan["steps"] is validated (realarm.validate) before it is returned; BrickPlanError says why not

Heights are mm above PR[21] (the cup tip on the sheet: R[13] = 0), the same as find's "height".  A brick's
"top" is its top face (the cup lands on the flat middle at body height; studs add 6.8 mm round it).

Rotation: the cup is round, so the brick turns with the wrist.  Turning a brick by d degrees = pick with the
wrist at a and put it down at a + d (TOUCH2 allows R[15] -90..+90).  A rectangle looks the same every 180 deg
(a square every 90), so the equivalent turn that keeps both angles inside the limit (and is smallest) is used.
wrist_sign in realcam/bricks.json says which way +R[15] turns a brick seen from above (+1 = counter-clockwise,
robot +X towards +Y): CHECK IT on the first rotate (TOUCH_V2.md step 4).

Travel: between pick and place the arm moves at one travel height, high enough that the carried brick's bottom
clears every brick (and its studs) near its path by `clearance` mm, and never above R[13] = 150.  A stack whose
top face would be above 150 mm (four D2 courses = 153.6) is refused, as is any move whose path cannot clear.
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from . import config as C

BRICKS_JSON = os.path.join(C.ROOT, "realcam", "bricks.json")
REAL_MM_S, PER_MOVE_S = 38.0, 1.0          # 5 Dec: TOUCH2 moves measured ~38 mm/s plus ~1 s per move


class BrickPlanError(Exception):
    pass


def load_kinds(path: Optional[str] = None) -> dict:
    """realcam/bricks.json (REALCAM_DIR copy first, like realcam does)."""
    cands = [path] if path else []
    if os.environ.get("REALCAM_DIR"):
        cands.append(os.path.join(os.environ["REALCAM_DIR"], "bricks.json"))
    cands.append(BRICKS_JSON)
    for p in cands:
        if p and os.path.isfile(p):
            with open(p, encoding="utf-8") as f:
                return json.load(f)
    raise BrickPlanError("realcam/bricks.json is missing")


# ------------------------------------------------------------------ small geometry (robot XY, degrees)
def _rot(a_deg: float, v: Sequence[float]) -> Tuple[float, float]:
    a = math.radians(a_deg)
    c, s = math.cos(a), math.sin(a)
    return c * v[0] - s * v[1], s * v[0] + c * v[1]


def wrap(a: float, period: float = 360.0) -> float:
    """a in (-period/2, period/2]."""
    v = (float(a) + period / 2.0) % period - period / 2.0
    return period / 2.0 if abs(v + period / 2.0) < 1e-9 else v


def rect(x: float, y: float, yaw: float, L: float, W: float, grow: float = 0.0) -> List[Tuple[float, float]]:
    hl, hw = L / 2.0 + grow, W / 2.0 + grow
    return [(x + px, y + py) for px, py in (_rot(yaw, p) for p in ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw)))]


def _clip(subject, clipper):
    """Sutherland-Hodgman: subject polygon clipped by a convex clipper (both counter-clockwise)."""
    out = list(subject)
    n = len(clipper)
    for i in range(n):
        a, b = clipper[i], clipper[(i + 1) % n]
        inp, out = out, []
        if not inp:
            break

        def inside(p):
            return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= -1e-9

        def cross(p, q):
            x1, y1, x2, y2 = p[0], p[1], q[0], q[1]
            x3, y3, x4, y4 = a[0], a[1], b[0], b[1]
            den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
            if abs(den) < 1e-12:
                return q
            t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / den
            return x1 + t * (x2 - x1), y1 + t * (y2 - y1)

        s = inp[-1]
        for e in inp:
            if inside(e):
                if not inside(s):
                    out.append(cross(s, e))
                out.append(e)
            elif inside(s):
                out.append(cross(s, e))
            s = e
    return out


def _area(p) -> float:
    return 0.5 * abs(sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p))))


def overlap_area(r1, r2) -> float:
    c = _clip(r1, r2)
    return _area(c) if len(c) >= 3 else 0.0


def _inside(pt, poly) -> bool:
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        if (b[0] - a[0]) * (pt[1] - a[1]) - (b[1] - a[1]) * (pt[0] - a[0]) < -1e-9:
            return False
    return True


def seg_dist(p, a, b) -> float:
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


# ------------------------------------------------------------------ bricks in the cell
@dataclass
class Brick:
    id: str
    kind: str
    colour: str
    x: float
    y: float
    yaw: float                  # robot degrees (long axis from robot +X)
    base: float                 # bottom face, mm above the sheet (0 = on the sheet)
    k: dict = field(repr=False, default_factory=dict)
    fixed: bool = False         # the baseplate: never picked
    conf: float = 1.0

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
    def sym(self):
        return float(self.k.get("sym_deg", 180.0))

    @property
    def stud_h(self):
        return float(self.k.get("stud_h", 0.0)) if self.k.get("studs") else 0.0

    @property
    def radius(self):
        return math.hypot(self.L, self.W) / 2.0

    def footprint(self, grow: float = 0.0):
        return rect(self.x, self.y, self.yaw, self.L, self.W, grow)

    def world(self, pts) -> List[Tuple[float, float]]:
        return [(self.x + p[0], self.y + p[1]) for p in (_rot(self.yaw, q) for q in pts)]

    def as_dict(self):
        return {"id": self.id, "kind": self.kind, "colour": self.colour, "x": round(self.x, 2), "y": round(self.y, 2),
                "yaw": round(self.yaw, 2), "base": round(self.base, 2), "top": round(self.top, 2)}


def stud_check(upper: Brick, lower: Brick, tol: float = 2.0) -> dict:
    """Does `upper` sit on `lower` on the stud grid?  Every stud of the lower part that is under the upper part's
    footprint must meet a socket of the upper part (within tol mm), the long axes parallel or crossed at 90 deg.
    Returns {"ok", "engaged", "problems", "support_share"}."""
    probs = []
    if lower.fixed is False and lower.k.get("stackable") is False or upper.k.get("stackable") is False:
        probs.append(f"{upper.kind} on {lower.kind}: one of them does not stack (standing on end or no sockets)")
    if not lower.k.get("studs"):
        probs.append(f"{lower.id} ({lower.kind}) has no studs on top: nothing stacks on it")
    rel = wrap(upper.yaw - lower.yaw, 90.0)
    if abs(rel) > 2.0:
        probs.append(f"{upper.id} would sit {rel:+.0f} deg off the grid of {lower.id} (only 0 / 90 / 180 deg work)")
    up_fp = upper.footprint(-2.0)
    socks = upper.world(upper.k.get("sockets", []))
    engaged, missing = 0, []
    for s in lower.world(lower.k.get("studs", [])):
        if not _inside(s, up_fp):
            continue
        if any(math.hypot(s[0] - q[0], s[1] - q[1]) <= tol for q in socks):
            engaged += 1
        else:
            missing.append(s)
    if missing:
        probs.append(f"{len(missing)} stud(s) of {lower.id} would land on a solid part of {upper.id} (no socket there): "
                     f"move it along by 16 / 32 mm")
    share = overlap_area(upper.footprint(), lower.footprint()) / max(1.0, upper.L * upper.W)
    if not probs and engaged == 0:
        probs.append(f"no stud of {lower.id} engages {upper.id}: it would sit loose")
    return {"ok": not probs, "engaged": engaged, "problems": probs, "support_share": round(share, 2)}


def choose_wrist(d: float, sym: float, lim: float = 90.0) -> Tuple[float, float, float]:
    """(pick angle a, place angle a + d', d') with d' = d + k * sym the smallest equivalent turn for which both
    angles fit in -lim..+lim (pick angle as near 0 as it can be).  BrickPlanError if no equivalent fits."""
    best = None
    for k in range(-4, 5):
        c = d + k * sym
        lo, hi = max(-lim, -lim - c), min(lim, lim - c)
        if lo > hi + 1e-9:
            continue
        a = min(max(0.0, lo), hi)
        key = (round(abs(c), 6), round(abs(a), 6), -c)
        if best is None or key < best[0]:
            best = (key, a, a + c, c)
    if best is None:
        raise BrickPlanError(f"a turn of {d:.0f} deg cannot be done within the wrist limit +-{lim:.0f} deg (R[15])")
    return round(best[1], 2), round(best[2], 2), round(best[3], 2)


class World:
    """What the planner knows: the bricks (from a find), the sheet height, the limits, and the plan so far."""

    def __init__(self, bricks: List[Brick], cfg=None, kinds: Optional[dict] = None, z_ref: Optional[float] = None,
                 s2r=None, press: float = 15.0, hover: float = 50.0, speed: float = 20.0, clearance: float = 10.0,
                 place_gap: float = 1.0, turn_h: Optional[float] = None):
        self.cfg = cfg or C.load()
        self.kinds = kinds or load_kinds()
        self.tl = C.touch_limits(self.cfg)
        self.bricks = list(bricks)
        self.z_ref = float(z_ref if z_ref is not None else self.tl["pr21_z"])
        self.s2r = s2r
        self.press, self.hover, self.speed = float(press), float(hover), float(speed)
        self.clearance, self.place_gap = float(clearance), float(place_gap)
        self.gap = 2.0                       # mm kept between a brick put down and its neighbours
        self.sign = float(self.kinds.get("wrist_sign", 1.0))
        self.lim = float(self.tl.get("angle_max", 90.0))
        # planner heights are above the sheet as the cameras see it (z_ref); TOUCH2's R[13] is above PR[21]
        self.h_off = self.z_ref - float(self.tl["pr21_z"])
        self.h_max = float(self.tl["r13_max"]) - self.h_off
        self.h_min = float(self.tl["r13_min"]) - self.h_off
        # turn_h (buildloop, 5 Dec, issue #73): mm above PR[21] (R[13]) where the wrist may turn.  Set: every
        # wrist turn happens in place (XY fixed) at that height, and every sideways move is made at that height
        # with the wrist fixed.  None: the old plans (the wrist turns during the move between hovers).
        self.turn_h = None if turn_h is None else float(turn_h)
        self.moves: List[dict] = []          # one per transfer (for the summary and the travel height)
        self.tail: List[dict] = []           # plan steps after the transfers (seat pushes, park: buildloop)
        self.notes: List[str] = []
        self.warnings: List[str] = []

    # ---------------------------------------------------------- building a world
    @classmethod
    def from_find(cls, res: dict, cfg=None, kinds: Optional[dict] = None, min_conf: float = 0.6, s2r=None, **kw):
        kinds = kinds or load_kinds()
        cfg = cfg or C.load()
        tl = C.touch_limits(cfg)
        dz = float(tl.get("real_z_offset", 0.0))
        bricks, skipped, plates = [], [], []
        for b in res.get("bricks", []):
            if "x" not in b:
                skipped.append(f"{b.get('id')}: no robot coordinates (no sheet2robot.json when it was found)")
                continue
            if b.get("confidence", 0.0) < min_conf:
                skipped.append(f"{b.get('id')}: confidence {b.get('confidence')} under {min_conf}")
                continue
            k = kinds["kinds"].get(b["kind"])
            if k is None:
                skipped.append(f"{b.get('id')}: kind {b['kind']} is not in bricks.json")
                continue
            # bottom above the sheet the cameras see (find assumes every brick stands on it: 0, unless a later
            # finder reports bricks standing on something)
            if b.get("top_z") is not None and b.get("plate_z") is not None:
                base = float(b["top_z"]) - float(b["plate_z"]) - float(k["H"])
            else:
                base = 0.0
            bricks.append(Brick(b["id"], b["kind"], b.get("colour", "?"), float(b["x"]), float(b["y"]),
                                float(b.get("yaw", b.get("angle", 0.0))), max(0.0, base), k, conf=b.get("confidence", 1)))
            if b.get("plate_z") is not None:
                plates.append(float(b["plate_z"]) - dz)
        z_ref = sorted(plates)[len(plates) // 2] if plates else None
        w = cls(bricks, cfg, kinds, z_ref=z_ref, s2r=s2r, **kw)
        w.notes += [f"left out {s}" for s in skipped]
        return w

    @classmethod
    def from_bricks(cls, rows: Sequence[dict], cfg=None, kinds: Optional[dict] = None, **kw):
        """A world from plain rows {"id", "kind", "colour", "x", "y", "yaw", "base" (mm above the sheet, or "top"),
        "fixed" (optional: never picked, e.g. bricks already built into a structure), "conf"} (buildloop, 5 Dec).
        Rows whose kind is not in bricks.json are left out (with a note)."""
        kinds = kinds or load_kinds()
        bricks, skipped = [], []
        for r in rows:
            k = kinds["kinds"].get(r["kind"])
            if k is None:
                skipped.append(f"{r.get('id')}: kind {r['kind']} is not in bricks.json")
                continue
            base = float(r["base"]) if r.get("base") is not None else float(r.get("top", k["H"])) - float(k["H"])
            bricks.append(Brick(str(r["id"]), r["kind"], r.get("colour", "?"), float(r["x"]), float(r["y"]),
                                float(r.get("yaw", 0.0)), max(0.0, base), k, fixed=bool(r.get("fixed", False)),
                                conf=float(r.get("conf", 1.0))))
        w = cls(bricks, cfg, kinds, **kw)
        w.notes += [f"left out {s}" for s in skipped]
        return w

    def get(self, ref) -> Brick:
        """A brick by id ("tan_D2_1"), by list number (1-based, as find prints them) or by kind ("D2": the most
        confident one)."""
        movable = [b for b in self.bricks if not b.fixed]
        if isinstance(ref, Brick):
            return ref
        s = str(ref)
        for b in movable:
            if b.id == s:
                return b
        if s.isdigit() and 1 <= int(s) <= len(movable):
            return movable[int(s) - 1]
        same = [b for b in movable if b.kind == s or f"{b.colour}_{b.kind}" == s]
        if same:
            return max(same, key=lambda b: b.conf)
        raise BrickPlanError(f"no brick {ref!r} (have: {', '.join(b.id for b in movable) or 'none'})")

    def add_baseplate(self, x: float, y: float, yaw: float) -> Brick:
        k = dict(self.kinds.get("baseplate") or {})
        if not k:
            raise BrickPlanError("bricks.json has no baseplate entry")
        b = Brick("baseplate", "D5", "white", x, y, yaw, 0.0, k, fixed=True)
        self.bricks.append(b)
        return b

    # ---------------------------------------------------------- questions
    def support_under(self, fp, ignore=()) -> Tuple[float, List[Brick]]:
        """The highest top face under footprint fp (0 = the sheet) and the bricks at that height."""
        top, sup = 0.0, []
        a = _area(fp)
        for b in self.bricks:
            if b in ignore or overlap_area(fp, b.footprint()) < 0.15 * a:    # a corner overlap is a clash, not a
                continue                                                     # support (see transfer)
            if b.top > top + 0.5:
                top, sup = b.top, [b]
            elif abs(b.top - top) <= 0.5:
                sup.append(b)
        return top, sup

    def path_need(self, a, b, carried: Optional[Brick], ignore=()) -> Tuple[float, List[str]]:
        """Lowest cup height (above the sheet) for a straight move from a to b (XY) at one height so that the cup
        (or the carried brick's bottom) clears every brick near the path by `clearance` mm."""
        r_c = carried.radius if carried is not None else 21.0
        h_c = carried.H if carried is not None else 0.0
        need, who = 0.0, []
        for o in self.bricks:
            if o is carried or o in ignore:
                continue
            if seg_dist((o.x, o.y), a, b) < o.radius + r_c + self.clearance:
                n = o.top + o.stud_h + h_c + self.clearance
                if n > need:
                    need, who = n, [o.id]
        return need, who

    def on_sheet(self, fp) -> bool:
        if self.s2r is None:
            return True
        from realcam.sheet import SHEET_H, SHEET_W
        for X, Y in fp:
            sx, sy = self.s2r.to_sheet(X, Y)
            if not (-2.0 <= sx <= SHEET_W + 2.0 and -2.0 <= sy <= SHEET_H + 2.0):
                return False
        return True

    # ---------------------------------------------------------- one pick -> (turn) -> place
    def transfer(self, brick, x: float, y: float, yaw: float, on: Optional[List[Brick]] = None, why: str = "",
                 check_studs: bool = True, press: Optional[float] = None, pick_press: Optional[float] = None,
                 grip: Optional[Sequence[float]] = None, aim: Optional[Sequence[float]] = None,
                 pick_aim: Optional[Sequence[float]] = None, gap: Optional[float] = None) -> dict:
        """Plan moving `brick` so it ends centred at (x, y) with robot yaw `yaw`, on whatever is under it there
        (or on `on`).  Updates the world.  Returns the transfer record (steps are made in steps()).

        Optional (buildloop, 5 Dec; all default to the old behaviour):
          press / pick_press  mm the cup presses into the top at the place / pick (default: the world's press)
          grip      [du, dv] mm: the cup on the brick's top this far from its centre, in the brick's own frame
          aim       [dx, dy] or [dx, dy, dyaw]: robot mm / deg added to where the cup goes down at the place (a
                    learnt correction).  The world still records the brick at (x, y, yaw): checks use that.
          pick_aim  [dx, dy]: robot mm added to the cup at the pick (a learnt pick correction)
          gap       mm kept from neighbours for this brick (default the world's gap, 2 mm)"""
        b = self.get(brick)
        if b.fixed:
            raise BrickPlanError(f"{b.id} is fixed (the baseplate is never picked)")
        if b.k.get("pickable") is False:
            raise BrickPlanError(f"{b.id} ({b.kind}) is not pickable")
        if any(o is not b and not o.fixed and overlap_area(o.footprint(), b.footprint()) > 1.0
               and o.base >= b.top - 0.5 for o in self.bricks):
            raise BrickPlanError(f"{b.id} has another brick on top of it")
        new = Brick(b.id, b.kind, b.colour, x, y, yaw, 0.0, b.k)
        fp = new.footprint()
        top_under, sup = self.support_under(fp, ignore=(b,))
        if on is not None:
            sup = [s for s in on]
            top_under = max(s.top for s in sup)
        new.base = top_under
        # a brick sits flat on the highest face under it: anything poking up into its body?
        for o in self.bricks:
            if o is b or o in sup:
                continue
            g_ = self.gap if gap is None else float(gap)
            if overlap_area(fp, o.footprint(g_)) > 1.0 and o.top > top_under + 0.5:
                raise BrickPlanError(f"the spot for {b.id} at ({x:.0f}, {y:.0f}, yaw {yaw:.0f}) is taken by {o.id} "
                                     f"(keep {g_:.0f} mm between bricks)")
        stud_reports = []
        if sup and check_studs:
            for s in sup:
                r = stud_check(new, s)
                stud_reports.append({"on": s.id, **r})
                if not r["ok"]:
                    raise BrickPlanError(f"{b.id} on {s.id}: " + "; ".join(r["problems"]))
            share = overlap_area(fp, sup[0].footprint()) / max(1.0, new.L * new.W) if len(sup) == 1 else 1.0
            if share < 0.5:
                self.warnings.append(f"{b.id} overhangs {sup[0].id}: only {share * 100:.0f} % of it is supported")
        if not self.on_sheet(fp) and top_under < 0.5:
            self.warnings.append(f"{b.id} would end partly off the A3 sheet (the cameras may not see it there)")
        pl = self.cfg["plate"]
        for X, Y in fp:
            if not (pl["x_min"] - 1 <= X <= pl["x_max"] + 1 and pl["y_min"] - 1 <= Y <= pl["y_max"] + 1):
                raise BrickPlanError(f"{b.id} at ({x:.0f}, {y:.0f}) would hang off the plate")
        if new.top > self.h_max + 1e-6:
            raise BrickPlanError(f"{b.id}'s top face would be {new.top:.1f} mm above the sheet: TOUCH2 takes the cup to "
                                 f"{self.h_max + self.h_off:.0f} mm above PR[21] at most (R[13]). Fewer courses "
                                 f"(D2: 3 at most, top 115.2)")
        aim = [float(v) for v in (aim or ())] + [0.0] * (3 - len(aim or ()))
        pick_aim = [float(v) for v in (pick_aim or ())][:2] + [0.0] * (2 - len((pick_aim or ())[:2]))
        g = [float(v) for v in (grip or (0.0, 0.0))][:2]
        pr_place = self.press if press is None else float(press)
        pr_pick = self.press if pick_press is None else float(pick_press)
        for what, v in (("place press", pr_place), ("pick press", pr_pick)):
            if v > MAX_PRESS_MM + 1e-6 or v < 0:
                raise BrickPlanError(f"{what} {v:.1f} mm is outside 0..{MAX_PRESS_MM:.0f} mm (the cup's plunger)")
        if math.hypot(aim[0], aim[1]) > MAX_AIM_MM + 1e-6 or math.hypot(*pick_aim) > MAX_PICK_AIM_MM + 1e-6:
            raise BrickPlanError(f"a learnt aim of ({aim[0]:.1f}, {aim[1]:.1f}) / pick aim ({pick_aim[0]:.1f}, "
                                 f"{pick_aim[1]:.1f}) mm is beyond the {MAX_AIM_MM:.0f} / {MAX_PICK_AIM_MM:.0f} mm limit")
        d = wrap((yaw + aim[2] - b.yaw) * self.sign, 360.0)
        a_pick, a_place, d_used = choose_wrist(d, b.sym, self.lim)
        pick_h = b.top - pr_pick
        place_h = new.top - pr_place + self.place_gap
        for what, h in (("pick", pick_h), ("place", place_h)):
            if h < self.h_min - 1e-6:
                raise BrickPlanError(f"{what} contact for {b.id} would be {h + self.h_off:.1f} mm above PR[21] "
                                     f"(R[13] min {self.h_min + self.h_off:.0f}): press less")
        start = self.moves[-1]["place_xy"] if self.moves else None
        need1, who1 = self.path_need(start, (b.x, b.y), None, ignore=(b,)) if start else (0.0, [])
        need2, who2 = self.path_need((b.x, b.y), (x, y), b, ignore=(b,))
        # where the cup goes down: the brick centre, + the grip offset turned with the brick, + any learnt aim
        gp, gq = _rot(b.yaw, g), _rot(yaw + aim[2], g)
        pick_xy = (b.x + gp[0] + pick_aim[0], b.y + gp[1] + pick_aim[1])
        place_xy = (x + gq[0] + aim[0], y + gq[1] + aim[1])
        rec = {"brick": b.id, "kind": b.kind, "from": [round(b.x, 1), round(b.y, 1), round(b.yaw, 1)],
               "to": [round(x, 1), round(y, 1), round(yaw, 1)], "pick_xy": pick_xy, "place_xy": place_xy,
               "pick_h": pick_h, "place_h": place_h, "pick_top": b.top, "place_top": new.top,
               "a_pick": a_pick, "a_place": a_place, "turn": d_used, "on": [s.id for s in sup],
               "need_h": max(need1, need2), "need_by": sorted(set(who1 + who2)), "studs": stud_reports, "why": why,
               "base": new.base, "press_pick": pr_pick, "press_place": pr_place}
        if any(abs(v) > 1e-9 for v in aim + pick_aim + g):
            rec.update(aim=[round(v, 2) for v in aim], pick_aim=[round(v, 2) for v in pick_aim],
                       grip=[round(v, 2) for v in g])
        self.moves.append(rec)
        b.x, b.y, b.yaw, b.base = x, y, yaw, new.base       # the world after this transfer
        return rec

    # ---------------------------------------------------------- plan file
    def travel_h(self) -> float:
        need = max([m["need_h"] for m in self.moves] + [0.0])
        if need > self.h_max + 1e-6:
            worst = max(self.moves, key=lambda m: m["need_h"])
            raise BrickPlanError(f"moving {worst['brick']} needs the cup {need:.0f} mm above the sheet to clear "
                                 f"{', '.join(worst['need_by'])} (TOUCH2 allows {self.h_max:.0f}, R[13] 150): move "
                                 f"that brick out of the way or choose another path")
        want = max([max(m["pick_top"], m["place_top"]) + self.hover for m in self.moves] + [0.0])
        return round(max(need, min(want, self.h_max)), 1)

    def steps(self) -> List[dict]:
        if not self.moves and not self.tail:
            raise BrickPlanError("nothing to do")
        th = self.travel_h()
        z = self.z_ref
        out = [{"op": "check", "note": "start: vacuum off, nothing on the cup", "expect": {"holding": False}}]

        def sxy(X, Y):                       # for realarm run --servo (camera nudges at each hover)
            if self.s2r is None:
                return {}
            sx, sy = self.s2r.to_sheet(X, Y)
            return {"sheet_xy": [round(sx, 2), round(sy, 2)]}

        if self.turn_h is not None:
            out = self._steps_turn_h(out, th, sxy) + [dict(t) for t in self.tail]
            keep = []
            for st in out:                    # drop a move to exactly where the previous move ended
                if keep and st["op"] == "move" and keep[-1]["op"] == "move" and \
                        st["xyz_mm"] == keep[-1]["xyz_mm"] and st["yaw_deg"] == keep[-1]["yaw_deg"]:
                    continue
                keep.append(st)
            return keep
        for m in self.moves:
            px, py = m["pick_xy"]
            qx, qy = m["place_xy"]
            out.append({"op": "pick", "xyz_mm": [round(px, 1), round(py, 1), round(z + m["pick_h"], 1)],
                        "yaw_deg": m["a_pick"], "speed_pct": self.speed,
                        "approach_mm": round(th - m["pick_h"], 1), "retreat_mm": round(th - m["pick_h"], 1),
                        "part": m["brick"], **sxy(px, py),
                        "note": f"pick {m['brick']} (wrist {m['a_pick']:+.0f}), press "
                                f"{m.get('press_pick', self.press):.0f} mm into its top"})
            out.append({"op": "place", "xyz_mm": [round(qx, 1), round(qy, 1), round(z + m["place_h"], 1)],
                        "yaw_deg": m["a_place"], "speed_pct": self.speed,
                        "approach_mm": round(th - m["place_h"], 1), "retreat_mm": round(th - m["place_h"], 1),
                        "part": m["brick"], **sxy(qx, qy),
                        "note": (f"put {m['brick']} down" + (f" on {', '.join(m['on'])}" if m["on"] else " on the sheet")
                                 + (f", turned {m['turn']:+.0f} deg" if abs(m["turn"]) > 0.05 else "")
                                 + f" (wrist {m['a_place']:+.0f})")})
        return out + [dict(t) for t in self.tail]

    def global_need(self) -> Tuple[float, str]:
        """Height (above the sheet) at which the cup can cross ANY part of the cell: the tallest top seen + its
        studs + clearance (at least 25 mm over the top, the team's carry rule), + the tallest brick carried in
        this plan.  The moves to and from the park spot cross the whole cell, so they use this."""
        carried = max([float(self.kinds["kinds"].get(m["kind"], {}).get("H", 0.0)) for m in self.moves] + [0.0])
        need, who = 0.0, ""
        for o in self.bricks:
            n = o.top + max(o.stud_h + self.clearance, 25.0) + carried
            if n > need:
                need, who = n, o.id
        return need, who

    def turn_height(self, th: Optional[float] = None) -> float:
        """The safe turn / carry height above the sheet (planner frame): turn_h (R[13]) capped to TOUCH2's top,
        never below the travel height or the height that clears everything in the cell (global_need).
        BrickPlanError when that is above TOUCH2's top."""
        th = self.travel_h() if th is None else th
        need, who = self.global_need()
        if need > self.h_max + 1e-6:
            raise BrickPlanError(f"crossing the cell safely needs the cup {need:.0f} mm above the sheet (over {who}), "
                                 f"but the arm goes to {self.h_max:.0f} mm at most: the build is too tall to carry over")
        return round(max(min(float(self.turn_h) - self.h_off, self.h_max), th, need), 1)

    def _steps_turn_h(self, out: List[dict], th: float, sxy) -> List[dict]:
        """Transfers with the wrist turning only in place at the safe height T, and sideways moves only at T with
        the wrist fixed.  The plan starts and ends with the wrist at 0 (the park pose)."""
        T = self.turn_height(th)
        z = self.z_ref
        cur = {"xy": None, "h": None, "w": 0.0}
        # every buildloop plan starts at the park spot (each one ends there): straight up / down to T over it
        # first, so the cup crosses the cell at T, never on a diagonal from the park spot (review B3)

        def mv(x, y, h, w, note):
            out.append({"op": "move", "xyz_mm": [round(x, 1), round(y, 1), round(z + h, 1)], "yaw_deg": round(w, 2),
                        "speed_pct": self.speed, "note": note})
            cur.update(xy=(x, y), h=h, w=w)

        def go(x, y, w, what):
            """To (x, y) at T with the wrist at w: up first, turn in place, then across (wrist fixed)."""
            if cur["xy"] is not None and cur["h"] is not None and cur["h"] < T - 0.05:
                mv(cur["xy"][0], cur["xy"][1], T, cur["w"], f"straight up to the safe turn height {T:.0f} mm")
            if cur["xy"] is not None and abs(w - cur["w"]) > 0.05:
                mv(cur["xy"][0], cur["xy"][1], T, w, f"turn the wrist in place to {w:+.0f} (at {T:.0f} mm)")
            if cur["xy"] is None or math.hypot(x - cur["xy"][0], y - cur["xy"][1]) > 0.05 or cur["h"] != T:
                mv(x, y, T, cur["w"], f"across at {T:.0f} mm, wrist fixed at {cur['w']:+.0f}: {what}")
            if abs(w - cur["w"]) > 0.05:
                mv(x, y, T, w, f"turn the wrist in place to {w:+.0f} (at {T:.0f} mm)")

        if self.moves:
            mv(PARK_XY[0], PARK_XY[1], T, 0.0, f"from the park spot: to the safe height {T:.0f} mm first")
        for m in self.moves:
            px, py = m["pick_xy"]
            qx, qy = m["place_xy"]
            go(px, py, m["a_pick"], f"over {m['brick']}")
            out.append({"op": "pick", "xyz_mm": [round(px, 1), round(py, 1), round(z + m["pick_h"], 1)],
                        "yaw_deg": m["a_pick"], "speed_pct": self.speed,
                        "approach_mm": round(th - m["pick_h"], 1), "retreat_mm": round(th - m["pick_h"], 1),
                        "part": m["brick"], **sxy(px, py),
                        "note": f"pick {m['brick']} (wrist {m['a_pick']:+.0f}), press "
                                f"{m.get('press_pick', self.press):.0f} mm into its top"})
            cur.update(xy=(px, py), h=th, w=m["a_pick"])
            go(qx, qy, m["a_place"], f"carry {m['brick']}")
            out.append({"op": "place", "xyz_mm": [round(qx, 1), round(qy, 1), round(z + m["place_h"], 1)],
                        "yaw_deg": m["a_place"], "speed_pct": self.speed,
                        "approach_mm": round(th - m["place_h"], 1), "retreat_mm": round(th - m["place_h"], 1),
                        "part": m["brick"], **sxy(qx, qy),
                        "note": (f"put {m['brick']} down" + (f" on {', '.join(m['on'])}" if m["on"] else " on the sheet")
                                 + (f", turned {m['turn']:+.0f} deg" if abs(m["turn"]) > 0.05 else "")
                                 + f" (wrist {m['a_place']:+.0f})")})
            cur.update(xy=(qx, qy), h=th, w=m["a_place"])
        if cur["xy"] is not None:
            mv(cur["xy"][0], cur["xy"][1], T, cur["w"], f"straight up to the safe turn height {T:.0f} mm")
        return out

    def scene(self, start: List[Brick]) -> dict:
        """The bricks as simulator boxes where they started (realarm/simrun.py: picks and places in physics)."""
        parts = []
        for b in start:
            if b.fixed and (b.id == "baseplate" or b.kind == "D5"):    # bricks fixed by buildloop (built into the
                continue                                               # structure) are still obstacles: kept
            parts.append({"name": b.id, "colour": "orange" if b.colour == "tan" else "white",
                          "size": [b.L, b.W, b.H], "pos": [round(b.x, 2), round(b.y, 2)], "yaw": round(b.yaw, 2),
                          "mass": float(b.k.get("mass_kg", 0.06)), "z": round(self.z_ref + b.base, 2)
                          if b.base > 0.5 else None})
        return {"parts": parts}

    def summary(self, th: float) -> dict:
        n_moves = 6 * len(self.moves)                       # hover, descend, rise per pick and per place
        dist, prev = 0.0, None
        for m in self.moves:
            for xy, h in ((m["pick_xy"], m["pick_h"]), (m["place_xy"], m["place_h"])):
                if prev is not None:
                    dist += math.hypot(xy[0] - prev[0], xy[1] - prev[1])
                dist += 2 * (th - h)
                prev = xy
        return {"transfers": len(self.moves), "travel_h": th, "moves": n_moves, "path_mm": round(dist),
                "est_real_s": round(dist / REAL_MM_S + n_moves * PER_MOVE_S)}


def finish(w: World, name: str, start: List[Brick], validate_it: bool = True, scene: bool = True,
           park: bool = False) -> dict:
    """The plan file for everything the world has planned so far, validated (BrickPlanError if not).
    park=True (buildloop): end with the cup parked clear of the cameras (add_park), so they can look at once."""
    if park and not any(str(t.get("note", "")).startswith("park") for t in w.tail):
        add_park(w)
    if not w.tl.get("v2"):
        raise BrickPlanError("brick plans need TOUCH2 (R[14] switches the cup, R[15] turns the wrist); the settings "
                             "say plain TOUCH (realarm/settings.json touch_v2), where yaw is ignored")
    steps = w.steps()
    th = w.travel_h()
    plan = {"name": name, "source": "bricks", "frame": "LR Mate world frame, mm, cup tip",
            "made_by": "python -m realcam bricks plan (realarm/brickplan.py; never sent to a robot by itself)",
            "steps": steps,
            "bricks": {"moves": [{k: v for k, v in m.items() if k not in ("pick_xy", "place_xy")} for m in w.moves],
                       "after": [b.as_dict() for b in w.bricks if not b.fixed],
                       "sheet_z": round(w.z_ref, 2), "wrist_sign": w.sign, "press_mm": w.press,
                       "summary": w.summary(th), "warnings": list(w.warnings), "notes": list(w.notes)}}
    if scene:
        plan["scene"] = w.scene(start)
    if validate_it:
        from .validate import validate
        rep = validate(plan, w.cfg)
        if not rep["ok"]:
            raise BrickPlanError("the plan does not pass realarm's checks: " + "; ".join(rep["problems"][:4]))
        plan["bricks"]["summary"]["checked_moves"] = rep["n_moves"]
    return plan


def _snapshot(w: World) -> List[Brick]:
    return [Brick(b.id, b.kind, b.colour, b.x, b.y, b.yaw, b.base, b.k, b.fixed, b.conf) for b in w.bricks]


# ------------------------------------------------------------------ the four commands
def plan_move(w: World, brick, x: Optional[float] = None, y: Optional[float] = None, yaw: Optional[float] = None,
              turn: Optional[float] = None, **kw) -> dict:
    """Pick `brick`, put it down centred at robot (x, y) (default: where it is) with robot yaw `yaw` (or turned
    by `turn` degrees; default: as it is)."""
    start = _snapshot(w)
    b = w.get(brick)
    x = b.x if x is None else float(x)
    y = b.y if y is None else float(y)
    if yaw is None:
        yaw = b.yaw + (float(turn) if turn is not None else 0.0)
    w.transfer(b, x, y, float(yaw), why="move")
    return finish(w, f"bricks move {b.id}", start, **kw)


def plan_rotate(w: World, brick, deg: float, **kw) -> dict:
    """Pick `brick`, turn it by deg degrees (robot frame, + = counter-clockwise from above), put it back down in
    the same place."""
    start = _snapshot(w)
    b = w.get(brick)
    w.transfer(b, b.x, b.y, b.yaw + float(deg), why=f"rotate {deg:+.0f}")
    return finish(w, f"bricks rotate {b.id} {deg:+.0f}", start, **kw)


def stack_pose(w: World, top: Brick, base: Brick, offset: Optional[float] = None, cross: bool = False):
    """Where `top` goes on `base`: along base's long axis by `offset` mm (None: the smallest offset on the stud
    grid, tried 0, +-16, +-32 ...), yaw = base's (+90 if cross)."""
    yaw = base.yaw + (90.0 if cross else 0.0)
    offs = [float(offset)] if offset is not None else [0.0, 16.0, -16.0, 32.0, -32.0, 48.0, -48.0, 64.0, -64.0]
    last = None
    for o in offs:
        dx, dy = _rot(base.yaw, (o, 0.0))
        probe = Brick(top.id, top.kind, top.colour, base.x + dx, base.y + dy, yaw, base.top, top.k)
        r = stud_check(probe, base)
        share = overlap_area(probe.footprint(), base.footprint()) / max(1.0, probe.L * probe.W)
        if r["ok"] and (share >= 0.5 or offset is not None):
            return base.x + dx, base.y + dy, yaw, o
        last = r
    raise BrickPlanError(f"{top.id} ({top.kind}) does not fit on {base.id} ({base.kind}) on the stud grid: "
                         + "; ".join((last or {}).get("problems", ["no offset works"])))


def plan_stack(w: World, top, base, offset: Optional[float] = None, cross: bool = False, **kw) -> dict:
    """Pick `top` and put it on `base`, studs in sockets."""
    start = _snapshot(w)
    t, b = w.get(top), w.get(base)
    if t is b:
        raise BrickPlanError("a brick cannot go on itself")
    x, y, yaw, o = stack_pose(w, t, b, offset, cross)
    w.transfer(t, x, y, yaw, on=[b], why=f"stack on {b.id} (offset {o:+.0f} mm{', crossed' if cross else ''})")
    return finish(w, f"bricks stack {t.id} on {b.id}", start, **kw)


def default_brick(w: World) -> Brick:
    """The movable brick nearest PR[21] (the sheet centre)."""
    cx, cy = w.tl["pr21_xy"]
    c = [b for b in w.bricks if not b.fixed]
    if not c:
        raise BrickPlanError("no brick found to pick")
    return min(c, key=lambda b: math.hypot(b.x - cx, b.y - cy))


def default_base(w: World) -> Brick:
    """The stackable brick with studs nearest PR[21] (the sheet centre)."""
    cx, cy = w.tl["pr21_xy"]
    c = [b for b in w.bricks if not b.fixed and b.k.get("studs") and b.k.get("stackable", True) and b.base < 0.5]
    if not c:
        raise BrickPlanError("no brick with studs to build on")
    return min(c, key=lambda b: math.hypot(b.x - cx, b.y - cy))


def plan_tower(w: World, count: int = 2, base=None, tops: Optional[List] = None, cross: bool = False, **kw) -> dict:
    """A tower of `count` bricks: base (default: default_base) plus count-1 bricks stacked straight up
    (default: the nearest stackable bricks with sockets)."""
    start = _snapshot(w)
    b = w.get(base) if base is not None else default_base(w)
    if count < 2:
        raise BrickPlanError("a tower needs at least 2 bricks")
    used = [b]
    if tops:
        ts = [w.get(t) for t in tops]
    else:
        pool = [o for o in w.bricks if o is not b and not o.fixed and o.k.get("sockets")
                and o.k.get("stackable", True)]
        ts = sorted(pool, key=lambda o: (o.kind != b.kind, math.hypot(o.x - b.x, o.y - b.y)))[:count - 1]
    if len(ts) < count - 1:
        raise BrickPlanError(f"a tower of {count} needs {count - 1} more stackable bricks; found {len(ts)}")
    cur = b
    for i, t in enumerate(ts):
        x, y, yaw, o = stack_pose(w, t, cur, None, cross and i % 2 == 0)
        w.transfer(t, x, y, yaw, on=[cur], why=f"course {i + 2} on {cur.id}")
        used.append(t)
        cur = t
    return finish(w, f"bricks tower of {count} on {b.id}", start, **kw)


def plan_build(w: World, spec: dict, **kw) -> dict:
    """A small build from JSON:
        {"name": "...", "origin": {"x": X, "y": Y, "yaw": A}   (robot mm / deg; or "origin_sheet": sheet mm / deg)
         "surface": "sheet" | "baseplate"                     (baseplate: a D5 centred on the origin, along it)
         "placements": [{"kind": "D2", "colour": "tan", "at": [u, v], "yaw": 0, "pick": "tan_D2_2"}, ...]}
    `at` is the brick centre in mm in the build frame (u along the origin yaw), yaw relative to it (0 / 90 / 180).
    Each placement lands on whatever is already under it (the sheet, the baseplate or bricks placed before it) and
    must sit on the stud grid.  Bricks are taken from the find: `pick` if given, else the nearest unused one of
    that kind (and colour).  Bricks marked fixed in the world (the baseplate, or bricks already built into the
    structure by buildloop) are never picked and never count as in the way.
    Optional per placement (buildloop, 5 Dec): "press", "pick_press", "grip", "aim", "pick_aim", "gap", passed to
    World.transfer (see there)."""
    start = _snapshot(w)
    o = spec.get("origin")
    if o is None and spec.get("origin_sheet") is not None:
        if w.s2r is None:
            raise BrickPlanError("origin_sheet needs realcam/sheet2robot.json")
        os_ = spec["origin_sheet"]
        X, Y = w.s2r.to_robot(float(os_["x"]), float(os_["y"]))
        o = {"x": X, "y": Y, "yaw": w.s2r.yaw_to_robot(float(os_.get("yaw", 0.0)))}
    if o is None:
        cx, cy = w.tl["pr21_xy"]
        o = {"x": cx, "y": cy, "yaw": 0.0}
        w.notes.append("no origin in the build file: built round PR[21] (the sheet centre), yaw 0")
    ox, oy, oyaw = float(o["x"]), float(o["y"]), float(o.get("yaw", 0.0))
    if spec.get("surface", "sheet") == "baseplate":
        w.add_baseplate(ox, oy, oyaw)
    used = set()
    pls = spec.get("placements") or []
    if not pls:
        raise BrickPlanError("the build file has no placements")
    targets = []
    for i, p in enumerate(pls):
        u, v = (float(t) for t in p.get("at", [0.0, 0.0]))
        dx, dy = _rot(oyaw, (u, v))
        targets.append((ox + dx, oy + dy, oyaw + float(p.get("yaw", 0.0))))
    for i, (p, (X, Y, yaw)) in enumerate(zip(pls, targets)):
        if p.get("pick") is not None:
            b = w.get(p["pick"])
        else:
            cand = [b for b in w.bricks if not b.fixed and b.id not in used and b.kind == p.get("kind")
                    and (p.get("colour") in (None, b.colour))]
            if not cand:
                raise BrickPlanError(f"placement {i + 1}: no unused {p.get('colour') or ''} {p.get('kind')} brick found")
            b = min(cand, key=lambda c: math.hypot(c.x - X, c.y - Y))
        if b.id in used:
            raise BrickPlanError(f"placement {i + 1}: {b.id} is already used")
        if p.get("kind") and b.kind != p["kind"]:
            raise BrickPlanError(f"placement {i + 1}: {b.id} is a {b.kind}, the build wants a {p['kind']}")
        # a brick the build has not moved yet, sitting in this spot, would be built on or over
        fp = rect(X, Y, yaw, b.L, b.W)
        for o_ in w.bricks:
            if o_.fixed or o_.id in used or o_ is b:
                continue
            if overlap_area(o_.footprint(w.gap), fp) > 1.0:
                raise BrickPlanError(f"placement {i + 1}: {o_.id} is in the build area: move it off first")
        opts = {k: p[k] for k in ("press", "pick_press", "grip", "aim", "pick_aim", "gap") if p.get(k) is not None}
        w.transfer(b, X, Y, yaw, why=f"build placement {i + 1}", **opts)
        used.add(b.id)
    return finish(w, spec.get("name") or f"bricks build ({len(pls)} placements)", start, **kw)


# ------------------------------------------------------------------ buildloop additions (5 Dec): seat push and park
PARK_XY = (120.0, 440.0)          # scripts/PARK_CLEAR_T1.bat: off the +X side of the sheet, clear of the cameras' view
PARK_H = 300.0                    # mm above PR[21] (R[13]); TOUCH2 allows 0..500 since 12:06 on 5 Dec
MAX_SEAT_MM = 25.0                # place press + re-seat push, at most (the plunger takes 35 mm)
MAX_PRESS_MM = 21.0               # 15 mm press + 6 mm learnt, at most (buildloop's options; review S2)
MAX_AIM_MM = 15.0                 # learnt place aim + follow, at most
MAX_PICK_AIM_MM = 10.0


def park_steps(w: World, from_xy: Optional[Sequence[float]] = None, xy: Sequence[float] = PARK_XY,
               h: float = PARK_H, speed: Optional[float] = None, yaw: float = 0.0) -> List[dict]:
    """Plan steps that take the cup up to h mm above PR[21] (straight up over from_xy, else over the sheet centre)
    and then across to the park spot (PARK_CLEAR_T1), so neither pole camera sees the arm.  Moves only: no
    contact.  Refused if h is outside TOUCH2's height window."""
    if not (w.tl["r13_min"] <= h <= w.tl["r13_max"]):
        raise BrickPlanError(f"park height {h:.0f} mm is outside TOUCH2's window (R[13] "
                             f"{w.tl['r13_min']:.0f}..{w.tl['r13_max']:.0f})")
    z = round(float(w.tl["pr21_z"]) + float(h), 1)
    fx, fy = from_xy if from_xy is not None else w.tl["pr21_xy"]
    sp = w.speed if speed is None else float(speed)
    out = [{"op": "move", "xyz_mm": [round(float(fx), 1), round(float(fy), 1), z], "yaw_deg": float(yaw), "speed_pct": sp,
            "note": f"park: straight up to {h:.0f} mm above the sheet"}]
    if abs(float(yaw)) > 0.05:                # the wrist turns back to 0 in place, never while moving across
        out.append({"op": "move", "xyz_mm": [round(float(fx), 1), round(float(fy), 1), z], "yaw_deg": 0.0,
                    "speed_pct": sp, "note": "park: turn the wrist back to 0 in place"})
    out.append({"op": "move", "xyz_mm": [round(float(xy[0]), 1), round(float(xy[1]), 1), z], "yaw_deg": 0.0,
                "speed_pct": sp, "note": "park clear of the cameras (PARK_CLEAR_T1 spot)"})
    return out


def add_park(w: World, **kw) -> None:
    """Append the park move to the end of what the world has planned (after the last place)."""
    last = w.moves[-1]["place_xy"] if w.moves else None
    kw.setdefault("yaw", w.moves[-1]["a_place"] if w.moves else 0.0)
    if w.turn_h is not None:
        kw["h"] = max(float(kw.get("h", PARK_H)), w.turn_height() + w.h_off)    # never below the turn height
    w.tail.extend(park_steps(w, from_xy=last, **kw))


def plan_park(cfg=None, kinds: Optional[dict] = None, **kw) -> dict:
    """A plan file with only the park move (validated)."""
    w = World([], cfg, kinds)
    w.tail.extend([{"op": "check", "note": "start: nothing on the cup", "expect": {"holding": False}}]
                  + park_steps(w, **kw))
    plan = finish(w, "bricks park clear", [], scene=False)
    return plan


def plan_seat(w: World, brick, push: float = 3.0, press: Optional[float] = None, **kw) -> dict:
    """Re-seat push: the EMPTY cup comes down on the flat middle of `brick`'s top (a brick that is sitting on its
    studs) and presses `push` mm further than a normal place, then rises.  Uses a place step with the cup empty
    (TOUCH2 lets go: nothing is held).  The brick may be fixed (built into the structure)."""
    start = _snapshot(w)
    b = next((o for o in w.bricks if o.id == str(getattr(brick, "id", brick))), None)
    if b is None:
        raise BrickPlanError(f"no brick {brick!r} to press down")
    if push < 0 or push > 6.0:
        raise BrickPlanError(f"a re-seat push of {push:.1f} mm is outside 0..6 mm")
    pr = w.press if press is None else float(press)          # the press the place used (15 + learnt)
    if pr + push > MAX_SEAT_MM:
        push = max(0.0, MAX_SEAT_MM - pr)
    contact = b.top - pr + w.place_gap - float(push)
    if contact < w.h_min - 1e-6:
        raise BrickPlanError(f"the push on {b.id} would take the cup below R[13] min")
    need, who = w.path_need((b.x, b.y), (b.x, b.y), None, ignore=(b,))
    hover = min(max(b.top + b.stud_h + w.hover, need), w.h_max)
    z = w.z_ref
    pre, post = [], []
    if w.turn_h is not None:                  # across at the safe height with the wrist at 0, then down, then up
        T = max(w.turn_height(0.0), hover)
        pre = [{"op": "move", "xyz_mm": [PARK_XY[0], PARK_XY[1], round(z + T, 1)], "yaw_deg": 0.0,
                "speed_pct": w.speed, "note": f"from the park spot: to the safe height {T:.0f} mm first"},
               {"op": "move", "xyz_mm": [round(b.x, 1), round(b.y, 1), round(z + T, 1)], "yaw_deg": 0.0,
                "speed_pct": w.speed, "note": f"across at {T:.0f} mm, wrist 0: over {b.id}"}]
        post = [dict(pre[1], note=f"straight up to the safe turn height {T:.0f} mm")]
    w.tail.extend([{"op": "check", "note": "start: vacuum off, nothing on the cup", "expect": {"holding": False}}]
                  + pre + [
                   {"op": "place", "xyz_mm": [round(b.x, 1), round(b.y, 1), round(z + contact, 1)], "yaw_deg": 0.0,
                    "speed_pct": w.speed, "approach_mm": round(hover - contact, 1),
                    "retreat_mm": round(hover - contact, 1), "part": b.id,
                    "note": f"re-seat: press {b.id} down with the empty cup ({push:.0f} mm more than a place)"}]
                  + post)
    return finish(w, f"bricks seat {b.id}", start, **kw)


def cell_option(key: str, default=None):
    """A buildloop setting from config/hackathon_cell.json's "buildloop" section (default when it isn't there)."""
    try:
        with open(C.HK_PATH, encoding="utf-8") as f:
            v = (json.load(f).get("buildloop") or {}).get(key)
    except (OSError, ValueError):
        v = None
    return default if v is None else v


def default_turn_h(w_or_cfg=None) -> float:
    """buildloop's safe turn height (R[13] mm): config buildloop.turn_h_mm, else min(300, TOUCH2's top)."""
    tl = C.touch_limits(w_or_cfg if isinstance(w_or_cfg, dict) else C.load()) if not isinstance(w_or_cfg, World) \
        else w_or_cfg.tl
    return float(cell_option("turn_h_mm", min(300.0, float(tl["r13_max"]))))


def wrist_turn_problems(plan: dict, cfg=None, turn_h: Optional[float] = None, tol_deg: float = 0.5,
                        tol_mm: float = 0.5, big_deg: float = 30.0) -> List[str]:
    """Issue #73 check on a whole plan, move by move as the arm will make them (realarm.plan.expand): the wrist
    must never turn while the cup moves sideways, and a turn of more than big_deg only at turn_h (R[13] mm,
    default default_turn_h) or above.  Returns plain-words problems (empty = fine)."""
    from . import plan as P
    cfg = cfg or C.load()
    tl = C.touch_limits(cfg)
    T = default_turn_h(cfg) if turn_h is None else float(turn_h)
    z_turn = float(tl["pr21_z"]) + min(T, float(tl["r13_max"])) - 1.0
    norm = P.normalise(plan, cfg["realarm"])
    prims = P.expand(norm["steps"], cfg, fixed_wpr=tl["pr21_wpr"], yaw_on_fixed=bool(tl.get("v2")))
    probs, prev = [], None
    for pr in prims:
        if pr.kind != "move" or pr.pose is None:
            continue
        if prev is not None:
            dxy = math.hypot(pr.pose[0] - prev[0], pr.pose[1] - prev[1])
            dw = abs(wrap(pr.pose[5] - prev[5], 360.0))
            if dw > tol_deg and dxy > tol_mm:
                probs.append(f"the wrist turns {dw:.0f} deg while moving {dxy:.0f} mm from ({prev[0]:.0f}, "
                             f"{prev[1]:.0f}) to ({pr.pose[0]:.0f}, {pr.pose[1]:.0f}) (issue #73: turn in place only)")
            elif dw > big_deg and min(pr.pose[2], prev[2]) < z_turn:
                probs.append(f"the wrist turns {dw:.0f} deg at ({pr.pose[0]:.0f}, {pr.pose[1]:.0f}) below the safe "
                             f"turn height ({T:.0f} mm above PR[21])")
        prev = pr.pose
    return probs
