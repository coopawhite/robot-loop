"""Designs: turn a Goal into a Blueprint (a list of brick placements on the 32 mm stud grid) and the build file
realarm/brickplan.py plan_build() takes.

    from buildloop import goal, structures as S
    g = goal.parse("build a wall 4 bricks long")
    bp = S.design(g, scene.bricks, kinds_cfg, S.default_limits())
    if bp.problems: say(bp.problems[0]); maybe S.shrink(g, scene.bricks, kinds_cfg)
    spec = S.to_spec(bp)                        # the whole build:  brickplan.plan_build(world, spec)
    spec = S.to_spec_step(bp, i, picks)         # one brick at a time (the loop); see mark_built()

Build frame: u along the build yaw, v across it, mm from the origin (robot x, y, yaw); the origin is PR[21]
(the sheet centre) unless the goal, the caller or a baseplate Grid says otherwise.

How the designs sit on the studs (every design is checked here with brickplan's own stud_check, and the tests
plan each one through plan_build):
  * 2x4 bricks (D2 38.4 high, D7 76.8 high) have studs only at their ends (u +-48) and 8 sockets underneath, so a
    brick on top must have its sockets over those end studs: straight on top, or moved along by 32 / 64 mm.
  * Bricks in one course are laid end to end with a JOINT_MM (2 mm) gap, because brickplan refuses to put a
    brick within 2 mm of a neighbour (World.gap).  The design is drawn on the exact 32 mm grid and then spread
    out from its centre just enough to open those gaps; studs then miss their sockets by 1 to 1.4 mm, well inside
    brickplan's 2 mm stud tolerance and the bricks' 4.75 mm self-alignment.
  * wall, running bond: course 0 has L bricks end to end, course 1 has L-1 bricks each across a joint (offset half
    a brick, 64 mm: no half bricks exist, so the course is one brick shorter), course 2 like course 0, ...
    Stack bond: every course straight on the one below.
  * arch: two pillars along u at u = +-96 with a 2x4 lintel across them (64 mm opening).  The lintel's end
    sockets sit on the inner end studs of each pillar.  (Pillars crosswise under the lintel do NOT work: a
    crossed 2x4's studs are at its ends, outside the lintel's 64 mm width.)  With a D3 round arch part in the
    kinds and on the table: pillars at u = +-128 and the D3 on them (its feet sockets at +-80).
  * house: a ring of walls with interlocking corners: in even courses the front and back walls run through the
    corners, in odd courses the side walls do; a door gap in course 0 of the back wall (+v, the side away from
    the robot); optional caps (D4) on the four corners.
  * tower: straight up, heaviest bricks (D7) at the bottom.

Placement order: course by course from the bottom; within a course the brick farthest from the robot base
first.  brickplan carries every brick at one travel height that clears everything near its path (top + studs +
the carried brick + 10 mm), so the carried brick never passes low over placed bricks whatever the order; going
far-to-near means the arm never has to reach past a freshly placed brick to get to a farther spot, and no brick
is ever dropped into a slot between two placed neighbours along a course.
"""
from __future__ import annotations

import dataclasses
import math
import os
import re
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from .types import Blueprint, Goal, Grid, Placement, SeenBrick

JOINT_MM = 2.0                    # gap between bricks in a course (= realarm.brickplan World.gap)
CLEARANCE_MM = 10.0               # brickplan World.clearance: carried brick bottom over a placed brick's studs
STUD_TOL_MM = 2.0                 # brickplan stud_check tolerance
GRID_MM = 32.0
PR21_XY = (-189.485, 473.568)     # fallback only; default_limits() reads the config
KEEP = "keep (already built, never picked): "
ORDER_NOTE = ("order: bottom course first; in a course the brick farthest from the robot first (brickplan carries "
              "each brick high enough to clear everything near its path)")

COLOUR_GROUPS = ({"khaki", "tan", "beige", "sand", "brown"}, {"yellow", "gold"}, {"white", "cream"},
                 {"grey", "gray", "silver"}, {"red"}, {"orange"}, {"blue"}, {"green"}, {"black"}, {"pink"},
                 {"purple"})
KIND_NAMES = {"D1": "2x3 brick", "D2": "short brick", "D3": "round arch", "D4": "cap", "D7": "tall brick",
              "E1": "robot legs", "E2": "robot body", "E3": "robot head", "D7_end": "tall brick on its end"}


# ----------------------------------------------------------------------------- small helpers
def canon(colour: Optional[str]) -> Optional[str]:
    if colour is None:
        return None
    c = str(colour).lower().strip()
    for g in COLOUR_GROUPS:
        if c in g:
            return sorted(g)[0]
    return c


def same_colour(a: Optional[str], b: Optional[str]) -> bool:
    return a is None or b is None or canon(a) == canon(b)


def _kinds_of(kinds_cfg: dict) -> dict:
    return kinds_cfg["kinds"] if "kinds" in kinds_cfg else kinds_cfg


def _bp():
    from realarm import brickplan as BP          # lazy: keeps this module importable on its own
    return BP


def _rot(a_deg: float, u: float, v: float) -> Tuple[float, float]:
    a = math.radians(a_deg)
    return math.cos(a) * u - math.sin(a) * v, math.sin(a) * u + math.cos(a) * v


def to_robot(origin: Sequence[float], u: float, v: float, yaw: float = 0.0) -> Tuple[float, float, float]:
    dx, dy = _rot(origin[2], u, v)
    return origin[0] + dx, origin[1] + dy, origin[2] + yaw


def to_build(origin: Sequence[float], x: float, y: float, yaw: float = 0.0) -> Tuple[float, float, float]:
    u, v = _rot(-origin[2], x - origin[0], y - origin[1])
    return u, v, yaw - origin[2]


def label(kind: str, colour: Optional[str]) -> str:
    return f"{colour} {kind}" if colour else kind


def pick_of(p: Placement) -> Optional[str]:
    """The brick a placement must use (rotate / move / unstack), from its note "pick=<id>; ..."."""
    m = re.search(r"\bpick=([^;\s]+)", p.note or "")
    return m.group(1) if m else None


def default_limits(cfg=None) -> dict:
    """{"h_max", "box": {"x", "y"}, "pr21_xy", "clearance"} from config/hackathon_cell.json (TOUCH2 today:
    R[13] 0..500 above PR[21], box X -510..160, Y 150..745)."""
    try:
        from realarm import config as C
        tl = C.touch_limits(cfg or C.load())
        return {"h_max": tl["r13_max"], "box": {"x": list(tl["box"]["x"]), "y": list(tl["box"]["y"])},
                "pr21_xy": list(tl["pr21_xy"]), "clearance": CLEARANCE_MM, "angle_max": tl.get("angle_max", 90.0)}
    except Exception:
        from realcam.find import touch_limits
        L = touch_limits()
        return {"h_max": L["r13"][1], "box": {"x": L["x"], "y": L["y"]}, "pr21_xy": list(PR21_XY),
                "clearance": CLEARANCE_MM, "angle_max": 90.0}


def _sheet2robot():
    import json
    from realcam.calib import Sheet2Robot
    cands = []
    if os.environ.get("REALCAM_DIR"):
        cands.append(os.path.join(os.environ["REALCAM_DIR"], "sheet2robot.json"))
    cands.append(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "realcam",
                              "sheet2robot.json"))
    for p in cands:
        if os.path.isfile(p):
            with open(p, encoding="utf-8") as f:
                return Sheet2Robot(json.load(f))
    return None


# ----------------------------------------------------------------------------- slots and stock
@dataclasses.dataclass
class _Slot:
    u: float
    v: float
    yaw: float
    level: int
    options: Tuple[str, ...]            # acceptable kinds, best first
    want: Optional[str] = None          # wanted colour (as said) or None
    note: str = ""
    course: Optional[int] = None        # slots of one course share a kind (same height)
    kind: Optional[str] = None          # chosen
    colour: Optional[str] = None        # chosen (the colour name the cameras use, so plan_build matches it)
    brick: Optional[SeenBrick] = None   # the stock brick it was matched with (None = short)
    pick: Optional[str] = None          # forced pick (rotate / move / unstack)
    fixed_kind: bool = False


def family(K: dict) -> List[str]:
    """Stackable 2x4 kinds with studs and sockets (D7, D2 today), heaviest first."""
    out = [k for k, d in K.items() if isinstance(d, dict) and k.startswith("D") and d.get("studs") and d.get("sockets")
           and d.get("stackable", True) is not False and d.get("pickable", True) is not False
           and abs(float(d["L"]) - 128) < 1 and abs(float(d["W"]) - 64) < 1]
    return sorted(out, key=lambda k: (-float(K[k].get("mass_kg", 0.0)), k))


def usable(inv: Iterable[SeenBrick], K: dict) -> List[SeenBrick]:
    return [b for b in inv if b.kind in K and K[b.kind].get("pickable", True) is not False
            and K[b.kind].get("stackable", True) is not False]


def _base_of(b: SeenBrick, K: dict) -> float:
    return max(0.0, float(b.top) - float(K[b.kind]["H"])) if b.kind in K else 0.0


def _seen_rect(b: SeenBrick, K: dict, grow: float = 0.0):
    k = K.get(b.kind) or {"L": 128.0, "W": 64.0}
    return _bp().rect(b.x, b.y, b.yaw, float(k["L"]), float(k["W"]), grow)


def structures_in(inv: Sequence[SeenBrick], K: dict, touch_mm: float = 6.0) -> List[List[SeenBrick]]:
    """Groups of bricks that are built together (stacked or within touch_mm of each other)."""
    BP = _bp()
    n = len(inv)
    parent = list(range(n))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    rects = [_seen_rect(b, K, touch_mm / 2.0) for b in inv]
    for i in range(n):
        for j in range(i + 1, n):
            if BP.overlap_area(rects[i], rects[j]) > 1.0:
                parent[find(i)] = find(j)
    groups: Dict[int, List[SeenBrick]] = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(inv[i])
    return [g for g in groups.values() if len(g) >= 2 or any(_base_of(b, K) > 3.0 for b in g)]


class _Stock:
    def __init__(self, bricks: Sequence[SeenBrick]):
        self.left = list(bricks)
        self.all = list(bricks)

    def count(self, kind: str, want: Optional[str]) -> int:
        return sum(1 for b in self.left if b.kind == kind and same_colour(want, b.colour))

    def seen(self, kind: str, want: Optional[str]) -> int:
        return sum(1 for b in self.all if b.kind == kind and same_colour(want, b.colour))

    def take(self, kind: str, want: Optional[str], prefer: Optional[str] = None) -> Optional[SeenBrick]:
        c = [b for b in self.left if b.kind == kind and same_colour(want, b.colour)]
        if not c:
            return None
        if want is None:            # keep colours together: the colour already used, else the most plentiful
            cnt: Dict[str, int] = {}
            for b in c:
                cnt[canon(b.colour)] = cnt.get(canon(b.colour), 0) + 1
            c.sort(key=lambda b: (canon(b.colour) != canon(prefer), -cnt[canon(b.colour)], -b.conf, b.id))
        else:
            c.sort(key=lambda b: (-b.conf, b.id))
        self.left.remove(c[0])
        return c[0]


def _wanted(goal: Goal, level: int, n_levels: int, idx: int, n_in_level: int, by_level: bool) -> Optional[str]:
    cs = goal.colours
    if not cs:
        return None
    at = goal.extras.get("colour_at")
    if at == "bottom":
        return cs[0] if level == 0 else None
    if at == "top":
        return cs[0] if level == n_levels - 1 else None
    if len(cs) == 1:
        return cs[0]
    if by_level:
        return cs[min(len(cs) - 1, level * len(cs) // max(1, n_levels))]
    return cs[min(len(cs) - 1, idx * len(cs) // max(1, n_in_level))]


def _fillable(stock: _Stock, kind: str, group: List[_Slot]) -> int:
    left = list(stock.left)
    n = 0
    for s in sorted(group, key=lambda s: s.want is None):          # slots that want a colour first
        for b in left:
            if b.kind == kind and same_colour(s.want, b.colour):
                left.remove(b)
                n += 1
                break
    return n


def _allocate(slots: List[_Slot], stock: _Stock, uniform: Optional[str] = None) -> None:
    """Choose a kind and a stock brick for every slot.  Slots with the same `course` get one kind (one height);
    the others choose per slot, best option first.  uniform: force one kind for every slot that accepts it
    (used to report a shortage as one number)."""
    courses: Dict[object, List[_Slot]] = {}
    for s in sorted(slots, key=lambda s: (s.level, s.u, s.v)):
        key = ("c", s.level, s.course) if s.course is not None else ("s", id(s))
        courses.setdefault(key, []).append(s)
    prev_colour = None
    for key in sorted(courses, key=lambda k: min(s.level for s in courses[k])):
        group = courses[key]
        opts = group[0].options
        if uniform and uniform in opts and not group[0].fixed_kind:
            opts = (uniform,)
        best, best_n = opts[0], -1
        for k in opts:
            n = _fillable(stock, k, group)
            if n >= len(group):
                best, best_n = k, n
                break
            if n > best_n:
                best, best_n = k, n
        for s in sorted(group, key=lambda s: s.want is None):
            s.kind = best
            b = stock.take(best, s.want, prefer=prev_colour)
            s.brick = b
            s.colour = b.colour if b is not None else s.want
            if b is not None:
                prev_colour = b.colour


# ----------------------------------------------------------------------------- the shapes (exact 32 mm grid)
def _tower(goal: Goal, fam: List[str], n: int) -> List[_Slot]:
    opts = tuple(goal.kinds) or tuple(fam)
    return [_Slot(0.0, 0.0, 0.0, i, opts, _wanted(goal, i, n, 0, 1, True), note=f"tower course {i + 1}")
            for i in range(n)]


def _row(goal: Goal, fam: List[str], L: int) -> List[_Slot]:
    opts = tuple(goal.kinds) or tuple(fam)
    return [_Slot((i - (L - 1) / 2.0) * 128.0, 0.0, 0.0, 0, opts, _wanted(goal, 0, 1, i, L, False),
                  note=f"row brick {i + 1}") for i in range(L)]


def _wall(goal: Goal, fam: List[str], L: int, H: int) -> List[_Slot]:
    opts = tuple(goal.kinds) or tuple(fam)
    running = goal.bond != "stack" and L > 1
    out = []
    for c in range(H):
        odd = running and c % 2 == 1
        n = L - 1 if odd else L
        for i in range(n):
            u = (i + (0.5 if odd else 0.0) - (L - 1) / 2.0) * 128.0
            out.append(_Slot(u, 0.0, 0.0, c, opts, _wanted(goal, c, H, i, n, H > 1),
                             note=f"course {c + 1}" + (" (across a joint)" if odd else ""), course=c if H > 1 else None))
    return out


def _arch(goal: Goal, fam: List[str], K: dict, stock: _Stock) -> List[_Slot]:
    h = goal.height
    pillar_opts = tuple(goal.kinds) or tuple(fam)
    use_d3 = "D3" in K and stock.count("D3", None) > 0 and (not goal.kinds or "D3" in goal.kinds)
    du = 128.0 if use_d3 else 96.0
    out = []
    for c in range(h):
        for side in (-1, 1):
            out.append(_Slot(side * du, 0.0, 0.0, c, pillar_opts, _wanted(goal, c, h + 1, 0, 1, True),
                             note=f"{'left' if side < 0 else 'right'} pillar, course {c + 1}", course=c))
    if use_d3:
        out.append(_Slot(0.0, 0.0, 0.0, h, ("D3",), _wanted(goal, h, h + 1, 0, 1, True), note="round arch on top",
                         fixed_kind=True))
    else:
        lint = tuple(k for k in (tuple(goal.kinds) or tuple(reversed(fam))) if k in fam) or tuple(reversed(fam))
        out.append(_Slot(0.0, 0.0, 0.0, h, lint, _wanted(goal, h, h + 1, 0, 1, True),
                         note="lintel across both pillars"))
    return out


def _house(goal: Goal, fam: List[str], n: int, h: int, door: bool, roof: bool) -> List[_Slot]:
    """Ring of 2x4 bricks, outer size 4n x 4n studs; m = n - 1 side bricks per course."""
    opts = tuple(goal.kinds) or tuple(fam)
    G = GRID_MM
    m = n - 1
    out = []
    for c in range(h):
        if c % 2 == 0:
            fb = [((4 * k - 2 * n + 2) * G, side * (2 * n - 1) * G, 0.0) for side in (-1, 1) for k in range(n)]
            sd = [(side * (2 * n - 1) * G, (4 * k - 2 * n + 4) * G, 90.0) for side in (-1, 1) for k in range(m)]
        else:
            fb = [((4 * k - 2 * n + 4) * G, side * (2 * n - 1) * G, 0.0) for side in (-1, 1) for k in range(n - 1)]
            sd = [(side * (2 * n - 1) * G, (4 * k - 2 * n + 2) * G, 90.0) for side in (-1, 1) for k in range(m + 1)]
        for (u, v, yaw) in fb + sd:
            what = ("back wall" if v > 0 else "front wall") if yaw == 0 else ("right wall" if u > 0 else "left wall")
            if door and c == 0 and yaw == 0 and v > 0 and abs(u - (4 * (n // 2) - 2 * n + 2) * G) < 1:
                continue                                            # the door: back wall, course 1
            out.append(_Slot(u, v, yaw, c, opts, _wanted(goal, c, h, 0, 1, True), note=f"{what}, course {c + 1}",
                             course=c))
    if roof:
        for su in (-1, 1):
            for sv in (-1, 1):
                out.append(_Slot(su * (2 * n - 1) * G, sv * (2 * n - 1) * G, 0.0, h, ("D4",),
                                 _wanted(goal, h, h + 1, 0, 1, True), note="corner cap", fixed_kind=True))
    return out


def _figure(goal: Goal) -> List[_Slot]:
    names = (("E1", "legs"), ("E2", "body"), ("E3", "head"))
    return [_Slot(0.0, 0.0, 0.0, i, (k,), goal.colours[0] if goal.colours else None, note=f"robot {w}",
                  fixed_kind=True) for i, (k, w) in enumerate(names)]


# ----------------------------------------------------------------------------- spreading and checking
def _half(K: dict, kind: str, yaw: float) -> Tuple[float, float]:
    k = K.get(kind) or {"L": 128.0, "W": 64.0}
    L, W = float(k["L"]) / 2.0, float(k["W"]) / 2.0
    return (W, L) if int(round(yaw / 90.0)) % 2 else (L, W)


def _spread_factor(slots: List[_Slot], K: dict, joint: float) -> float:
    """Smallest uniform spread (from the build centre) that opens `joint` mm between touching bricks of a level."""
    s = 1.0
    if joint <= 0:
        return s
    for i, a in enumerate(slots):
        ha = _half(K, a.kind, a.yaw)
        for b in slots[i + 1:]:
            if a.level != b.level:
                continue
            hb = _half(K, b.kind, b.yaw)
            du, dv = abs(a.u - b.u), abs(a.v - b.v)
            su, sv = ha[0] + hb[0], ha[1] + hb[1]
            if du >= su - 0.5 and dv < sv - 0.5 and du > 1e-6 and du - su < joint:
                s = max(s, (su + joint) / du)
            elif dv >= sv - 0.5 and du < su - 0.5 and dv > 1e-6 and dv - sv < joint:
                s = max(s, (sv + joint) / dv)
    return s


def _simulate(slots: List[_Slot], K: dict, kinds_cfg: dict, baseplate: bool, existing=(), gap: float = 2.0):
    """Put the slots down in order on a pretend table with brickplan's own rules: base of each, its supports
    (slot indices), and problems (stud check, spot taken)."""
    BP = _bp()
    world: List[Tuple[object, int]] = [(b, -1) for b in existing]
    if baseplate:
        bk = dict(kinds_cfg.get("baseplate") or {}) if "kinds" in kinds_cfg else {}
        if bk:
            world.append((BP.Brick("baseplate", "D5", "white", 0.0, 0.0, 0.0, 0.0, bk, fixed=True), -1))
    bases, sups, probs = [], [], []
    for i, s in enumerate(slots):
        k = K.get(s.kind)
        if k is None:
            bases.append(0.0)
            sups.append(())
            probs.append(f"brick {i + 1}: kind {s.kind} is not in bricks.json")
            continue
        b = BP.Brick(f"brick {i + 1}", s.kind, s.colour or "?", s.u, s.v, s.yaw, 0.0, k)
        fp = b.footprint()
        a = BP._area(fp)
        top, sup = 0.0, []
        for o, j in world:
            if BP.overlap_area(fp, o.footprint()) < 0.15 * a:
                continue
            if o.top > top + 0.5:
                top, sup = o.top, [(o, j)]
            elif abs(o.top - top) <= 0.5:
                sup.append((o, j))
        b.base = top
        for o, j in world:
            if any(o is q for q, _ in sup):
                continue
            if BP.overlap_area(fp, o.footprint(gap)) > 1.0 and o.top > top + 0.5:
                probs.append(f"brick {i + 1} ({s.note}) would hit {o.id}: keep {gap:.0f} mm between bricks")
        for o, j in sup:
            r = BP.stud_check(b, o)
            if not r["ok"]:
                probs.append(f"brick {i + 1} ({s.note}) does not sit on the studs of {o.id}: "
                             + "; ".join(r["problems"]))
        bases.append(top)
        sups.append(tuple(j for _, j in sup if j >= 0))
        world.append((b, i))
    return bases, sups, probs


def _order(slots: List[_Slot], origin) -> List[_Slot]:
    def key(s):
        x, y, _ = to_robot(origin, s.u, s.v)
        return (s.level, -round(math.hypot(x, y), 1), s.u, s.v)
    return sorted(slots, key=key)


# ----------------------------------------------------------------------------- design
def _frame(goal: Goal, origin, grid: Optional[Grid], limits: dict, kinds_cfg: dict):
    notes, probs = [], []
    if origin is None:
        xy = limits.get("pr21_xy") or PR21_XY
        origin = (float(xy[0]), float(xy[1]), 0.0)
    ox, oy, oyaw = float(origin[0]), float(origin[1]), float(origin[2] if len(origin) > 2 else 0.0)
    surface, base0 = "sheet", 0.0
    o = goal.origin or "centre"
    if o.startswith("here"):
        try:
            x, y = (float(t) for t in o.split(None, 1)[1].split(","))
            ox, oy = x, y
        except Exception:
            probs.append(f"I could not read the place {o!r}")
    elif o.startswith("sheet"):
        try:
            sx, sy = (float(t) for t in o.split(None, 1)[1].split(","))
            s2r = _sheet2robot()
            if s2r is None:
                raise ValueError
            ox, oy = s2r.to_robot(sx, sy)
        except Exception:
            probs.append("I need the sheet-to-robot calibration (realcam/sheet2robot.json) to build at a sheet "
                         "position")
    if o == "baseplate":
        surface = "baseplate"
        if grid is not None and grid.source == "baseplate":
            ox, oy, oyaw = float(grid.x), float(grid.y), float(grid.yaw)
            base0 = float(grid.surface or kinds_cfg.get("baseplate_mm", 9.6))
        else:
            base0 = float(kinds_cfg.get("baseplate_mm", 9.6))
            notes.append(f"no baseplate seen: assuming it is centred at x {ox:.0f}, y {oy:.0f}, lined up with the "
                         f"build (tell me where it is, or let the cameras find it)")
    elif grid is not None and grid.source == "baseplate":
        notes.append("a baseplate is on the table: say 'on the baseplate' to build on it")
    return (ox, oy, oyaw + float(goal.yaw)), surface, base0, notes, probs


def _blueprint(goal, name, origin, surface, slots: List[_Slot], K, kinds_cfg, limits, stock: Optional[_Stock],
               inv, notes, probs, joint, existing_seen=(), check=True, spread=True) -> Blueprint:
    BP = _bp()
    notes, probs = list(notes), list(probs)
    if spread:
        s = _spread_factor(slots, K, joint)
        if s > 1.0:
            for sl in slots:
                sl.u, sl.v = sl.u * s, sl.v * s
    slots = _order(slots, origin)
    existing = []
    for b in existing_seen:
        u, v, yaw = to_build(origin, b.x, b.y, b.yaw)
        existing.append(BP.Brick(b.id, b.kind, b.colour, u, v, yaw, _base_of(b, K), K[b.kind], fixed=True))
    bases, sups, sprobs = _simulate(slots, K, kinds_cfg, surface == "baseplate", existing,
                                    gap=min(2.0, joint) if joint > 0 else 0.0)
    if check:
        probs += sprobs
    pls = []
    for i, (s, base) in enumerate(zip(slots, bases)):
        note = (f"pick={s.pick}; " if s.pick else "") + s.note
        pls.append(Placement(i, s.kind or "?", s.colour, round(s.u, 2), round(s.v, 2), round(s.yaw, 2), s.level,
                             round(base, 2), sups[i], note))
    # what it needs, and what is short
    needs: Dict[str, int] = {}
    for s in slots:
        needs[label(s.kind, s.colour)] = needs.get(label(s.kind, s.colour), 0) + 1
    if stock is not None:
        short: Dict[Tuple[str, Optional[str]], int] = {}
        for s in slots:
            key = (s.kind, s.want)
            short.setdefault(key, 0)
        missing = [s for s in slots if s.brick is None and not s.pick]
        if missing:
            for (kind, want) in short:
                need = sum(1 for s in slots if s.kind == kind and canon(s.want) == canon(want))
                seen = stock.seen(kind, want)
                if any(s.kind == kind and canon(s.want) == canon(want) for s in missing):
                    probs.append(f"needs {need} {label(kind, want)}, {seen} seen")
            tot = len([s for s in slots if not s.pick])
            have = len(stock.all)
            kinds_seen = {}
            for b in stock.all:
                kinds_seen[label(b.kind, b.colour)] = kinds_seen.get(label(b.kind, b.colour), 0) + 1
            seen_txt = ", ".join(f"{n} {k}" for k, n in sorted(kinds_seen.items())) or "none"
            probs.append(f"needs {tot} bricks in all; {have} usable seen ({seen_txt})")
    # heights: the top of each brick, and carrying the next brick over what is already built
    h_max = float(limits.get("h_max", 500.0))
    clear = float(limits.get("clearance", CLEARANCE_MM))
    high = 0.0
    for p in pls:
        k = K.get(p.kind) or {"H": 38.4}
        H = float(k["H"])
        top = p.base + H
        if top > h_max + 1e-6:
            probs.append(f"too tall: brick {p.index + 1}'s top would be {top:.0f} mm above the sheet; the arm takes "
                         f"the cup to {h_max:.0f} mm at most (R[13])")
            break
        if high + H + clear > h_max + 1e-6:
            probs.append(f"too tall: carrying brick {p.index + 1} over the build needs the cup at "
                         f"{high + H + clear:.0f} mm; the arm takes it to {h_max:.0f} mm at most (R[13])")
            break
        stud = float(k.get("stud_h", 0.0)) if k.get("studs") else 0.0
        high = max(high, top + stud)
    # reach: every placement centre inside TOUCH2's box
    box = limits.get("box") or {}
    if box:
        for p in pls:
            x, y, _ = to_robot(origin, p.u, p.v)
            if not (box["x"][0] <= x <= box["x"][1] and box["y"][0] <= y <= box["y"][1]):
                probs.append(f"brick {p.index + 1} at x {x:.0f}, y {y:.0f} is outside the TOUCH2 box "
                             f"(X {box['x'][0]:.0f}..{box['x'][1]:.0f}, Y {box['y'][0]:.0f}..{box['y'][1]:.0f})")
    # bricks lying where the build goes (the loop moves them off first)
    picks = {s.pick for s in slots if s.pick}
    ex_ids = {b.id for b in existing_seen}
    for b in inv:
        if b.id in picks or b.id in ex_ids:
            continue
        r = _seen_rect(b, K, 2.0)
        for p in pls:
            k = K.get(p.kind) or {"L": 128.0, "W": 64.0}
            x, y, yaw = to_robot(origin, p.u, p.v, p.yaw)
            if BP.overlap_area(r, BP.rect(x, y, yaw, float(k["L"]), float(k["W"]))) > 1.0:
                notes.append(f"{b.id} is where brick {p.index + 1} goes: move it off first")
                break
    # the wrist: R[15] +-90; a 2x4 looks the same every 180 deg, so any turn fits
    for kind in sorted({p.kind for p in pls}):
        if float((K.get(kind) or {}).get("sym_deg", 180.0)) > 180.0:
            notes.append(f"{kind} looks different every 360 deg: some turns need the wrist past +-90 (R[15])")
        if (K.get(kind) or {}).get("front_back_matters"):
            notes.append(f"{kind}: the cameras cannot tell its front from its back; check which way it faces")
    if any(p.level > 0 for p in pls) and goal.shape not in ("rotate", "move", "unstack"):
        notes.append(ORDER_NOTE)
    if existing_seen:
        notes.append(KEEP + ",".join(sorted(b.id for b in existing_seen)))
    return Blueprint(name=name, goal=goal, origin=tuple(round(v, 3) for v in origin), placements=tuple(pls),
                     surface=surface, needs=needs, problems=tuple(dict.fromkeys(probs)),
                     notes=tuple(dict.fromkeys(notes)))


def design(goal: Goal, inventory: Sequence[SeenBrick], kinds_cfg: dict, limits: Optional[dict] = None,
           origin: Optional[Tuple[float, float, float]] = None, grid: Optional[Grid] = None,
           joint: float = JOINT_MM) -> Blueprint:
    """A Blueprint for goal from the bricks seen.  problems (empty = buildable as it stands) says why not:
    short of bricks ("needs 12 D2, 4 seen"), too tall for R[13], outside the TOUCH2 box, or off the studs.
    notes: bricks lying in the way (the loop moves them off), the order used, and so on."""
    K = _kinds_of(kinds_cfg)
    limits = limits if limits is not None else default_limits()
    inv = list(inventory)
    fr, surface, base0, notes, probs = _frame(goal, origin, grid, limits, kinds_cfg)
    fam = family(K)
    for b in inv:
        if b.kind in K and K[b.kind].get("stackable") is False:
            notes.append(f"{b.id} is standing on its end: lay it flat if you want me to build with it")
        elif b.kind not in K:
            notes.append(f"{b.id}: kind {b.kind} is not in bricks.json, left out")
    shape = goal.shape
    if shape in ("rotate", "move"):
        return _single(goal, inv, K, kinds_cfg, limits, fr, notes, probs)
    if shape == "unstack":
        return _unstack(goal, inv, K, kinds_cfg, limits, fr, notes, probs)

    existing: List[SeenBrick] = []
    pool = usable(inv, K)
    if goal.on_existing:
        for g in structures_in(pool, K):
            existing += g
        pool = [b for b in pool if b not in existing]
    if shape == "arch" and goal.on_existing:
        bp = _arch_on_existing(goal, inv, existing, usable(inv, K), K, kinds_cfg, limits, notes, probs, fam)
        if bp is not None:
            return bp
    if shape not in ("tower", "row", "wall", "arch", "house", "figure"):
        return Blueprint(shape, goal, fr, (), problems=(f"I don't know how to build a {shape} yet",))

    def attempt(fam_order: List[str]) -> Blueprint:
        stock = _Stock(pool)
        nts, prs = list(notes), list(probs)
        if shape == "tower":
            n = goal.height
            if goal.extras.get("all"):
                opts = tuple(goal.kinds) or tuple(fam_order)
                want = goal.colours[0] if goal.colours else None
                c = sorted([b for b in pool if b.kind in opts and same_colour(want, b.colour)],
                           key=lambda b: opts.index(b.kind))
                h, n = 0.0, 0
                for b in c:
                    H = float(K[b.kind]["H"])
                    if h + H > float(limits.get("h_max", 500.0)) or h + 6.8 + H + CLEARANCE_MM > \
                            float(limits.get("h_max", 500.0)) and n:
                        break
                    h += H
                    n += 1
                n = max(2, n)
            slots = _tower(goal, fam_order, n)
            name = f"tower {n}"
        elif shape == "row":
            slots = _row(goal, fam_order, goal.length)
            name = f"row {goal.length}"
        elif shape == "wall":
            slots = _wall(goal, fam_order, goal.length, goal.height)
            name = f"wall {goal.length}x{goal.height}" + (" stack bond" if goal.bond == "stack" else "")
            if goal.length == 1 and goal.height > 1:
                nts.append("a wall one brick long is a tower: stacked straight up")
        elif shape == "arch":
            slots = _arch(goal, fam_order, K, stock)
            name = f"arch {goal.height}"
        elif shape == "house":
            door = bool(goal.extras.get("door", True))
            roof = bool(goal.extras.get("roof", False))
            n = max(2, goal.length)
            slots = _house(goal, fam_order, n, goal.height, door, roof)
            name = f"house {n}x{goal.height}" + (" with roof" if roof else "")
            if roof and "D4" not in K:
                prs.append("bricks.json has no caps (D4) for the roof")
        else:
            slots = _figure(goal)
            name = "robot figure"
            for k in ("E1", "E2", "E3"):
                if k not in K:
                    prs.append(f"bricks.json has no {k} ({KIND_NAMES[k]})")
        _allocate(slots, stock)
        if any(s.brick is None for s in slots):
            # report a shortage as one kind where it can be ("needs 12 D2, 4 seen"): the kind most of the stock is
            kinds_left: Dict[str, int] = {}
            for b in stock.all:
                if b.kind in fam:
                    kinds_left[b.kind] = kinds_left.get(b.kind, 0) + 1
            uni = max(fam, key=lambda k: (kinds_left.get(k, 0), k == "D2")) if fam else None
            stock = _Stock(pool)
            for s in slots:
                s.kind = s.colour = s.brick = None
            _allocate(slots, stock, uniform=uni)
        fr_ = fr
        if goal.on_existing and existing:
            fr2, moved = _clear_of(slots, fr, existing, K, limits)
            if moved:
                nts.append(f"built beside what is already there ({moved})")
                fr_ = fr2
        return _blueprint(goal, name, fr_, surface, slots, K, kinds_cfg, limits, stock, inv, nts, prs, joint,
                          existing_seen=existing if goal.on_existing else ())

    bp = attempt(fam)
    if any(p.startswith("too tall") for p in bp.problems) and not goal.kinds and len(fam) > 1:
        # heavy bricks first made it too tall: try the shortest bricks first
        short = sorted(fam, key=lambda k: (float(K[k]["H"]), k))
        bp2 = attempt(short)
        if len(bp2.problems) < len(bp.problems) or not any(p.startswith("too tall") for p in bp2.problems) \
                and len(bp2.problems) <= len(bp.problems):
            bp = dataclasses.replace(bp2, notes=bp2.notes + ("short bricks first, to keep it under the height "
                                                             "limit",))
    return bp


def _clear_of(slots, fr, existing, K, limits):
    """Shift the build origin along its own axes (32 mm steps) until it clears the existing bricks by 30 mm."""
    BP = _bp()
    ex = [_seen_rect(b, K, 15.0) for b in existing]
    box = limits.get("box") or {}

    def clear(o):
        for s in slots:
            k = K.get(s.kind) or K.get(s.options[0]) or {"L": 128.0, "W": 64.0}
            x, y, yaw = to_robot(o, s.u, s.v, s.yaw)
            if box and not (box["x"][0] <= x <= box["x"][1] and box["y"][0] <= y <= box["y"][1]):
                return False
            r = BP.rect(x, y, yaw, float(k["L"]), float(k["W"]), 15.0)
            if any(BP.overlap_area(r, e) > 0.0 for e in ex):
                return False
        return True
    if clear(fr):
        return fr, ""
    for step in range(1, 20):
        for du, dv, w in ((0, 1, "+v"), (0, -1, "-v"), (1, 0, "+u"), (-1, 0, "-u")):
            dx, dy = _rot(fr[2], du * step * GRID_MM, dv * step * GRID_MM)
            o = (fr[0] + dx, fr[1] + dy, fr[2])
            if clear(o):
                return o, f"moved {step * GRID_MM:.0f} mm along {w}"
    return fr, ""


def _arch_on_existing(goal, inv, existing, pool, K, kinds_cfg, limits, notes, probs, fam):
    """Two bricks already standing that can be pillars (same top, in line, 192 mm apart, nothing on them; part of
    a structure or on their own): just the lintel across them.  None if there is no such pair."""
    BP = _bp()
    cands = [b for b in pool if K[b.kind].get("studs") and
             not any(o is not b and _base_of(o, K) >= b.top - 0.5 and
                     BP.overlap_area(_seen_rect(o, K), _seen_rect(b, K)) > 1.0 for o in pool)]
    best = None
    for i, a in enumerate(cands):
        for b in cands[i + 1:]:
            if abs(a.top - b.top) > 3.0 or abs(BP.wrap(a.yaw - b.yaw, 180.0)) > 3.0:
                continue
            ax, ay = _rot(a.yaw, 1.0, 0.0)
            dx, dy = b.x - a.x, b.y - a.y
            along, across = dx * ax + dy * ay, -dx * ay + dy * ax
            if abs(abs(along) - 192.0) < 6.0 and abs(across) < 4.0:
                best = (a, b) if best is None or a.top > best[0].top else best
    if best is None:
        return None
    a, b = best
    keep = [a, b] + [x for g in structures_in(pool, K) if a in g or b in g for x in g]
    keep = list({x.id: x for x in keep}.values())
    existing = list({x.id: x for x in list(existing) + keep}.values())
    stock = _Stock([x for x in pool if x.id not in {e.id for e in existing}])
    o = ((a.x + b.x) / 2.0, (a.y + b.y) / 2.0, a.yaw)
    lvl = max(1, int(round(a.top / 38.4)))
    lint = tuple(k for k in (tuple(goal.kinds) or tuple(reversed(fam))) if k in fam) or tuple(reversed(fam))
    slots = [_Slot(0.0, 0.0, 0.0, lvl, lint, goal.colours[0] if goal.colours else None,
                   note=f"lintel across {a.id} and {b.id}")]
    _allocate(slots, stock)
    notes = list(notes) + [f"{a.id} and {b.id} are already pillars: only the lintel is needed"]
    return _blueprint(goal, "arch on existing pillars", o, "sheet", slots, K, kinds_cfg, limits, stock, inv, notes,
                      probs, JOINT_MM, existing_seen=existing, spread=False)


# ----------------------------------------------------------------------------- one-brick jobs
def directions(s2r=None) -> Dict[str, Tuple[float, float]]:
    """Robot-frame unit vectors for left / right / back / forward, as seen standing across the sheet from the
    robot and reading the sheet the right way up (sheet +x = right; the top of the page is towards the robot).
    'towards' / 'away' (the robot) depend on where the brick is: see _single."""
    try:
        s2r = s2r or _sheet2robot()
    except Exception:
        s2r = None
    if s2r is not None:
        x0, y0 = s2r.to_robot(0.0, 0.0)
        x1, y1 = s2r.to_robot(1.0, 0.0)
        x2, y2 = s2r.to_robot(0.0, 1.0)
        rx, ry = x1 - x0, y1 - y0
        dx, dy = x2 - x0, y2 - y0
    else:                                   # the 5 Dec fit: sheet x -> robot -X, sheet y (down the page) -> +Y
        rx, ry, dx, dy = -1.0, 0.0, 0.0, 1.0
    return {"right": (rx, ry), "left": (-rx, -ry), "forward": (dx, dy), "back": (-dx, -dy)}


def _target_brick(goal: Goal, inv: Sequence[SeenBrick], K: dict, fr):
    want = goal.colours[0] if goal.colours else None
    kind = goal.kinds[0] if goal.kinds else None
    c = [b for b in inv if b.kind in K and same_colour(want, b.colour) and (kind is None or b.kind == kind)
         and K[b.kind].get("pickable", True) is not False]
    if not c:
        what = " ".join(w for w in (want, KIND_NAMES.get(kind or "", kind)) if w) or "brick"
        return None, [], f"I can't see a {what}" + (" brick" if kind is None and want else "")
    BP = _bp()

    def covered(b):
        return any(o is not b and _base_of(o, K) >= b.top - 0.5 and BP.overlap_area(_seen_rect(o, K),
                                                                                  _seen_rect(b, K)) > 1.0 for o in inv)
    c.sort(key=lambda b: (covered(b), math.hypot(b.x - fr[0], b.y - fr[1])))
    notes = []
    if len(c) > 1:
        notes.append(f"there are {len(c)} that match: I chose {c[0].id}, the one nearest the sheet centre "
                     f"(say its colour or 'tall' / 'short' to choose another)")
    if covered(c[0]):
        return c[0], notes, f"{c[0].id} has another brick on top of it: take that one off first"
    return c[0], notes, None


def _single(goal, inv, K, kinds_cfg, limits, fr, notes, probs) -> Blueprint:
    b, n2, why = _target_brick(goal, inv, K, fr)
    notes = list(notes) + n2
    if b is None:
        return Blueprint(goal.shape, goal, fr, (), problems=tuple(probs + [why]), notes=tuple(notes))
    if why:
        probs = probs + [why]
    o = (b.x, b.y, b.yaw)
    base = _base_of(b, K)
    lvl = int(round(base / 38.4))
    if goal.shape == "rotate":
        deg = float(goal.extras.get("deg", 90.0))
        s = _Slot(0.0, 0.0, deg, lvl, (b.kind,), None, note=f"turn {deg:+.0f} deg in place", pick=b.id)
        notes.append(f"same as brickplan.plan_rotate(world, {b.id!r}, {deg:g})")
        if base > 0.5 and abs(_bp().wrap(deg, 90.0)) > 2.0:
            probs.append(f"{b.id} is sitting on another brick: only quarter turns keep it on the studs")
        name = f"rotate {b.id} {deg:+.0f}"
    else:
        dist = float(goal.extras.get("distance_mm", 100.0))
        if goal.extras.get("to_xy"):
            tx, ty = (float(t) for t in goal.extras["to_xy"])
        elif goal.extras.get("to_centre"):
            xy = limits.get("pr21_xy") or PR21_XY
            tx, ty = float(xy[0]), float(xy[1])
        else:
            d = str(goal.extras.get("direction", "left"))
            if d in ("towards", "away"):
                r = math.hypot(b.x, b.y) or 1.0
                ux, uy = -b.x / r, -b.y / r                      # towards the robot base (0, 0)
                if d == "away":
                    ux, uy = -ux, -uy
            else:
                ux, uy = directions().get(d, directions()["left"])
            tx, ty = b.x + ux * dist, b.y + uy * dist
        u, v, _ = to_build(o, tx, ty)
        s = _Slot(u, v, 0.0, 0, (b.kind,), None, note=f"move to x {tx:.0f}, y {ty:.0f}", pick=b.id)
        notes.append(f"same as brickplan.plan_move(world, {b.id!r}, {tx:.1f}, {ty:.1f})")
        name = f"move {b.id}"
        if base > 0.5:
            notes.append(f"{b.id} comes down off the brick it is on")
    s.kind, s.colour, s.brick = b.kind, b.colour, b
    others = [x for x in inv if x is not b]
    return _blueprint(goal, name, o, "sheet", [s], K, kinds_cfg, limits, None, others, notes, probs, JOINT_MM,
                      check=False, spread=False)


def _unstack(goal, inv, K, kinds_cfg, limits, fr, notes, probs) -> Blueprint:
    BP = _bp()
    up = sorted([b for b in inv if b.kind in K and _base_of(b, K) > 3.0], key=lambda b: -b.top)
    if goal.colours:
        up = [b for b in up if same_colour(goal.colours[0], b.colour)] or up
    if not up:
        return Blueprint("unstack", goal, fr, (), problems=tuple(probs + ["nothing is stacked up: there is nothing "
                                                                           "to take apart"]), notes=tuple(notes))
    stay = [b for b in inv if b not in up]
    taken = [_seen_rect(b, K, 12.0) for b in stay]
    box = limits.get("box") or {}
    s2r = None
    try:
        s2r = _sheet2robot()
    except Exception:
        pass
    if s2r is not None:                                      # the A3 sheet, 30 mm in from its edges
        cs = [s2r.to_robot(x, y) for x in (30.0, 390.0) for y in (30.0, 267.0)]
    else:
        cs = [(fr[0] - 180, fr[1] - 150), (fr[0] + 180, fr[1] + 120)]
    x0, x1 = min(c[0] for c in cs), max(c[0] for c in cs)
    y0, y1 = min(c[1] for c in cs), max(c[1] for c in cs)
    slots = []
    for b in up:
        k = K[b.kind]
        best = None
        for X in [x0 + i * 8.0 for i in range(int((x1 - x0) / 8.0) + 1)]:
            for Y in [y0 + j * 8.0 for j in range(int((y1 - y0) / 8.0) + 1)]:
                if box and not (box["x"][0] <= X <= box["x"][1] and box["y"][0] <= Y <= box["y"][1]):
                    continue
                r = BP.rect(X, Y, fr[2], float(k["L"]), float(k["W"]))
                if any(BP.overlap_area(r, t) > 0.0 for t in taken):
                    continue
                d = math.hypot(X - b.x, Y - b.y)
                if best is None or d < best[0]:
                    best = (d, X, Y)
        if best is None:
            probs.append(f"no free spot on the sheet for {b.id}: clear some room")
            continue
        _, X, Y = best
        taken.append(BP.rect(X, Y, fr[2], float(k["L"]), float(k["W"]), 12.0))
        u, v, _ = to_build(fr, X, Y)
        s = _Slot(u, v, 0.0, 0, (b.kind,), None, note="off the stack, down on the sheet", pick=b.id)
        s.kind, s.colour, s.brick = b.kind, b.colour, b
        slots.append(s)
    notes = list(notes) + ["top brick first; each one goes to the nearest free spot on the sheet"]
    bp = _blueprint(goal, "take apart", fr, "sheet", slots, K, kinds_cfg, limits, None, [], notes, probs, JOINT_MM,
                    check=False, spread=False)
    # keep top-first order (the generic order is bottom-first)
    order = {b.id: i for i, b in enumerate(up)}
    pls = sorted(bp.placements, key=lambda p: order.get(pick_of(p), 99))
    pls = tuple(dataclasses.replace(p, index=i, supports=()) for i, p in enumerate(pls))
    return dataclasses.replace(bp, placements=pls)


# ----------------------------------------------------------------------------- smaller versions
def shrink(goal: Goal, inventory: Sequence[SeenBrick], kinds_cfg: Optional[dict] = None,
           limits: Optional[dict] = None, origin=None, grid: Optional[Grid] = None) -> Optional[Goal]:
    """The biggest version of goal that can be built from the bricks seen (same shape if it can be, else a
    wall or a tower), or None.  extras["shrunk_from"] says what was asked."""
    if kinds_cfg is None:
        kinds_cfg = _bp().load_kinds()
    limits = limits if limits is not None else default_limits()

    def ok(g):
        try:
            return not design(g, inventory, kinds_cfg, limits, origin, grid).problems
        except Exception:
            return False
    ex = dict(goal.extras)
    ex["shrunk_from"] = f"{goal.shape} {goal.length}x{goal.height}"
    R = dataclasses.replace
    tries: List[Goal] = []
    s = goal.shape
    if s == "tower":
        tries = [R(goal, height=h, extras={k: v for k, v in ex.items() if k != "all"})
                 for h in range(goal.height - 1, 1, -1)]
    elif s in ("row",):
        tries = [R(goal, length=n, extras=ex) for n in range(goal.length - 1, 0, -1)]
    elif s == "wall":
        cands = [(L, H) for L in range(goal.length, 0, -1) for H in range(goal.height, 0, -1)
                 if (L, H) != (goal.length, goal.height)]

        def count(L, H):
            return sum((L - 1 if goal.bond != "stack" and L > 1 and c % 2 else L) for c in range(H))
        cands.sort(key=lambda lh: (-count(*lh), -lh[0]))
        tries = [R(goal, length=L, height=H, extras=ex) for L, H in cands]
    elif s == "arch":
        tries = [R(goal, height=h, extras=ex) for h in range(goal.height - 1, 0, -1)]
    elif s == "house":
        roof = bool(goal.extras.get("roof"))
        for n in range(goal.length, 1, -1):
            for h in range(goal.height, 0, -1):
                for r in ((True, False) if roof else (False,)):
                    g = R(goal, length=n, height=h, extras=dict(ex, roof=r))
                    if g != goal:
                        tries.append(g)
    else:
        return None
    for g in tries:
        if ok(g):
            return g
    if s in ("house", "arch", "row"):
        for L in range(4, 1, -1):
            for H in range(2, 0, -1):
                g = Goal("wall", length=L, height=H, colours=goal.colours, kinds=goal.kinds, origin=goal.origin,
                         yaw=goal.yaw, text=goal.text, extras=dict(ex, instead_of=s))
                if ok(g):
                    return g
    if s != "tower":
        for h in range(8, 1, -1):
            g = Goal("tower", height=h, colours=goal.colours, kinds=goal.kinds, origin=goal.origin, yaw=goal.yaw,
                     text=goal.text, extras=dict(ex, instead_of=s))
            if ok(g):
                return g
    return None


def explain(bp: Blueprint) -> str:
    """One plain sentence about a blueprint: what it uses, or the first thing in the way."""
    n = len(bp.placements)
    uses = ", ".join(f"{v} {k}" for k, v in sorted(bp.needs.items()))
    if bp.problems:
        return f"I can't build the {bp.name} as it is: {bp.problems[0]}."
    return f"The {bp.name} takes {n} brick{'s' if n != 1 else ''} ({uses})."


# ----------------------------------------------------------------------------- build files for brickplan
def kept(bp: Blueprint) -> List[str]:
    """Ids of bricks already built that the design stands on or beside ("add an arch"): never pick them."""
    for n in bp.notes:
        if n.startswith(KEEP):
            return [t for t in n[len(KEEP):].split(",") if t]
    return []


def to_spec(bp: Blueprint) -> dict:
    """The whole design as realarm/brickplan.py plan_build() takes it (placements in build order).  "built" lists
    bricks already standing that the design builds on or beside: call mark_built(world, spec["built"]) first."""
    ox, oy, oyaw = bp.origin
    pls = []
    for p in bp.placements:
        d = {"kind": p.kind, "at": [round(p.u, 2), round(p.v, 2)], "yaw": round(p.yaw, 2)}
        if p.colour:
            d["colour"] = p.colour
        pk = pick_of(p)
        if pk:
            d["pick"] = pk
        pls.append(d)
    spec = {"name": f"buildloop {bp.name}", "origin": {"x": round(ox, 2), "y": round(oy, 2), "yaw": round(oyaw, 3)},
            "surface": bp.surface, "placements": pls, "built": kept(bp)}
    if bp.goal.shape in ("rotate", "move") and pls:
        p = bp.placements[0]
        spec["op"] = bp.goal.shape
        spec["brick"] = pick_of(p)
        if bp.goal.shape == "rotate":
            spec["deg"] = p.yaw
        else:
            x, y, _ = to_robot(bp.origin, p.u, p.v)
            spec["to"] = [round(x, 2), round(y, 2)]
    return spec


def to_spec_step(bp: Blueprint, index: int, picks: Optional[dict] = None) -> dict:
    """A build file for ONE placement (the loop places one brick at a time).  picks: {placement index: brick id}
    for this placement (optional: else plan_build takes the nearest unused one of that kind and colour) and the
    ones already placed.  "built" lists the bricks already in place: before plan_build, call
    mark_built(world, spec["built"]) so brickplan treats them as fixed (never picked, not 'in the build area')."""
    picks = {int(k): v for k, v in (picks or {}).items()}
    full = to_spec(bp)
    if not 0 <= index < len(full["placements"]):
        raise IndexError(f"placement {index} is not in the {bp.name} ({len(full['placements'])} placements)")
    p = dict(full["placements"][index])
    if index in picks and picks[index]:
        p["pick"] = picks[index]
    spec = {k: v for k, v in full.items() if k != "placements"}
    spec["name"] = f"buildloop {bp.name}: brick {index + 1} of {len(full['placements'])}"
    spec["placements"] = [p]
    spec["step"] = index
    spec["built"] = kept(bp) + [picks[i] for i in range(index) if picks.get(i)]
    return spec


def mark_built(world, ids: Iterable[str]) -> int:
    """Mark bricks already placed by the build as fixed in a realarm.brickplan World, so plan_build neither picks
    them nor refuses because they are 'in the build area'.  Returns how many were marked."""
    ids = set(ids)
    n = 0
    for b in world.bricks:
        if b.id in ids:
            b.fixed = True
            n += 1
    return n
