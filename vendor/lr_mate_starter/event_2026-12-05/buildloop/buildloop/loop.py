"""The build loop (core agent, 5 Dec): the robot builds what it was asked for, one brick at a time, looking after
every brick, judging it, learning from it and fixing what went wrong.

    from buildloop.loop import run_build, run_practice, evaluate_session
    out = run_build("build a tower 2 bricks high", eyes, hands, mode="sim")

Per brick (closed loop):
    park -> look -> (first time) design the blueprint from the request and the bricks seen, say the plan in
    plain words, refuse with reasons if it can't be built -> for each placement in order: look, choose the brick
    (right kind and colour, not built into the structure: built bricks are `fixed` in brickplan's World so they
    are never picked), choose the grip, plan ONE placement (structures.to_spec_step + brickplan.plan_build) on a
    World made from the fresh look, with the learnt corrections added to the aim -> execute (dry run first; the
    real run only in real mode) -> park -> look -> judge -> doctor: next / retry / re-seat / repair / stop.

run_practice: no request: a self-training curriculum (turn in place, move to a free spot, stack 2, unstack,
wall of 2), on free spots spread over the sheet, scoring each and updating the memory.
evaluate_session: a fixed test (a tower of 2, three times) with the memory frozen: the stack rate of a memory
version.  That is how the loop "evaluates itself".

Nothing here talks to a controller: every motion is a plan file given to `hands` (execute.KitHands: dry run on
the pretend controller first, the real run only in real mode with Alastair holding the deadman).
"""
from __future__ import annotations

import inspect
import math
import os
import random
import time
from dataclasses import replace
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from realarm import brickplan as BP
from realarm import config as C

from . import doctor as D
from . import evaluate as E
from .memory import Memory, Session
from .types import Blueprint, Goal, Grip, Placement, Scene, SeenBrick, StepResult

COLOUR_ALIASES = {"tan": "khaki", "beige": "khaki", "khaki": "khaki", "gray": "grey"}
FOLLOW_CAP = 5.0          # mm: a brick follows the brick(s) it sits on by at most this much
FOLLOW_YAW_CAP = 3.0      # degrees
SLOW_SPEED = 10.0         # speed_pct after a drop
REAL_Y_MARGIN = 12.0      # mm kept inside the real-run Y limit (learnt aim and follow offsets move the cup)


def same_colour(want: Optional[str], have: Optional[str]) -> bool:
    if want is None or want == "" or want == "any":
        return True
    a, b = str(want).lower(), str(have or "").lower()
    return COLOUR_ALIASES.get(a, a) == COLOUR_ALIASES.get(b, b)


class BuildStop(Exception):
    pass


# ------------------------------------------------------------------ context
class Ctx:
    """Everything one session carries: the eyes, the hands, the memory, the log, the results."""

    def __init__(self, eyes, hands, *, mode: str = "sim", say: Callable[[str], None] = print,
                 memory: Optional[Memory] = None, session: Optional[Session] = None, learn: bool = True,
                 max_attempts: int = 3, cfg=None, kinds=None, servo: bool = False, task: str = "build",
                 rng: Optional[random.Random] = None):
        self.eyes, self.hands, self.mode, self.say = eyes, hands, mode, say
        self.session = session or Session(say=None, suffix=task)
        if memory is None:                     # the pretend cell and dry runs never touch the real arm's memory
            from . import memory as _M
            memory = Memory(path=os.path.join(_M.ROOT, "memory_sim.json")) if mode == "sim" else \
                Memory(path=None) if mode == "dry" else Memory()
        self.memory = memory
        # dry mode "sees" the plan's own prediction, servo mode is already camera-corrected: neither teaches the
        # memory (review S3, S4); servo mode also leaves the learnt aim out, so it isn't corrected twice
        self.servo = bool(servo)
        if mode == "dry" or self.servo:
            learn = False
        if not learn:
            self.memory.frozen = True
        self.learn = learn
        self.halted = ""                       # a real run (or a park) failed: no more hands calls (review B1)
        self.max_session_failures = 3 if mode == "real" else None      # review B2: one session-wide rule
        self.confirm = None
        self.expect_tops: List[float] = []     # tops (mm above the sheet) the next look should expect
        self.max_attempts = int(max_attempts)
        self.cfg = cfg or C.load()
        self.kinds = kinds or BP.load_kinds()
        self.tl = C.touch_limits(self.cfg)
        self.turn_h = BP.default_turn_h(self.cfg)      # issue #73: the wrist turns only in place at this height
        self.real_y_max = float(BP.cell_option("real_y_max", 500.0))
        # the camera poles stand inside the TOUCH2 box (A about (45, 726), B about (-421, 720)): keep every pick
        # and place below this Y until their keep-out circles are measured (review S1)
        self.pole_y_max = float(BP.cell_option("pole_y_max", 620.0))
        self.results: List[StepResult] = []
        self.speed = 20.0
        self.alt_grip: Dict[int, int] = {}
        self.task = task
        self.rng = rng or random.Random(0)
        self.recent_spots: List[Tuple[float, float]] = []
        self.n_plans = 0
        self.pick_near: Dict[int, Tuple[float, float]] = {}    # placement -> where its brick was at design time
        self.existing: List[Tuple[float, float, str]] = []     # bricks of a structure that was there before
        if servo and hasattr(hands, "servo"):
            hands.servo = True

    def tell(self, line: str) -> None:
        """Say it and log it."""
        self.session.text(line, say=False)
        self.say(line)

    def note(self, line: str) -> None:
        self.session.text(line, say=False)

    def kc(self, kind: str) -> dict:
        return self.kinds["kinds"].get(kind, {})

    @property
    def s2r(self):
        s = getattr(self.eyes, "s2r", None)
        try:
            s = s() if callable(s) and not hasattr(s, "to_sheet") else s
        except Exception:                      # noqa: BLE001
            s = None
        return s if s is not None and hasattr(s, "to_sheet") else None


# ------------------------------------------------------------------ looking
def look(ctx: Ctx, why: str) -> Optional[Scene]:
    """One look, logged.  None when the cameras fail."""
    if ctx.expect_tops and hasattr(ctx.eyes, "expect_tops"):   # perception looks near these heights first
        try:
            ctx.eyes.expect_tops = tuple(sorted(set(round(t, 1) for t in ctx.expect_tops)))
        except Exception:                      # noqa: BLE001
            pass
    try:
        sc = ctx.eyes.look(why)
    except Exception as e:                     # noqa: BLE001 -- a camera error becomes "not seen"
        ctx.note(f"look ({why}) failed: {e}")
        ctx.session.event("look", why=why, ok=False, error=str(e))
        return None
    ctx.session.event("look", why=why, ok=E.scene_ok(sc), n=len(sc.bricks), health=sc.health,
                      bricks=[{"id": b.id, "kind": b.kind, "colour": b.colour, "x": b.x, "y": b.y, "yaw": b.yaw,
                               "top": b.top, "conf": b.conf} for b in sc.bricks], warnings=list(sc.warnings),
                      images=list(sc.images))
    return sc


def look_retry(ctx: Ctx, why: str, tries: int = 3, park_between: bool = True) -> Optional[Scene]:
    for k in range(tries):
        sc = look(ctx, why if k == 0 else f"{why} (again {k})")
        if E.scene_ok(sc):
            return sc
        if k < tries - 1 and park_between:
            park(ctx)
    return None


def real_gate(ctx: Ctx, confirm: Optional[Callable[[str], bool]], what: str) -> bool:
    """Real mode: nothing goes to the hands until the operator has said yes to `what`.  Other modes: True."""
    if ctx.mode != "real":
        return True
    if confirm is None:
        ctx.tell("Real mode needs a typed yes before the arm moves: not starting.")
        return False
    ok = bool(confirm(what))
    ctx.session.event("confirm", what=what, ok=ok)
    return ok


def park(ctx: Ctx) -> bool:
    """Park the cup clear of the cameras.  A failed park ends the session (review B1): BuildStop."""
    if ctx.halted:
        raise BuildStop(ctx.halted)
    r = ctx.hands.park()
    ctx.session.event("park", ok=r.ok, reason=r.reason)
    if not r.ok:
        ctx.halted = f"the park move failed: {r.reason}"
        ctx.tell(f"The park move didn't work ({r.reason}). Stopping: nothing more will move.")
        raise BuildStop(ctx.halted)
    return r.ok


def hands_execute(ctx: Ctx, plan: dict, label: str, **event):
    """Every plan goes to the hands through here: nothing once the session has halted; a failed REAL run halts it."""
    if ctx.halted:
        raise BuildStop(ctx.halted)
    ex = ctx.hands.execute(plan, label)
    ev = {**event, "label": label, "ok": ex.ok, "reason": ex.reason, "plan": ex.plan_path, "log": ex.log_path, "secs": ex.secs}
    if ctx.mode == "real":
        ev["run_dir"] = getattr(ctx.hands, "last_run_dir", None)
    ctx.session.event("execute", **ev)
    from .execute import is_real_failure
    if is_real_failure(ex) or (ctx.mode == "real" and not ex.ok and getattr(ctx.hands, "halted", "")):
        ctx.halted = f"the real run stopped: {ex.reason}"
    return ex


def _up(scene: Scene) -> float:
    return float((scene.health or {}).get("sheet_above_pr21", 0.0))


def _match(scene: Scene, bp: Blueprint, built: Dict[int, str], ctx: Ctx):
    try:
        from .scene import match
    except ImportError:
        return None
    try:
        return match(scene, bp, dict(built), ctx.kinds)
    except Exception as e:                     # noqa: BLE001 -- fall back to the simple nearest-brick judge
        ctx.note(f"scene.match failed ({e}); judging by the nearest brick")
        return None


# ------------------------------------------------------------------ the design
def describe(bp: Blueprint, kinds: Optional[dict] = None) -> str:
    """The blueprint in plain words."""
    lines = [f"Plan: {bp.name}, {len(bp.placements)} brick{'s' if len(bp.placements) != 1 else ''}, centred at "
             f"({bp.origin[0]:.0f}, {bp.origin[1]:.0f}) turned {bp.origin[2]:.0f} deg, on the {bp.surface}."]
    for p in bp.placements:
        col = f"{p.colour} " if p.colour else ""
        on = ("on " + " and ".join(str(s) for s in p.supports)) if p.supports else f"on the {bp.surface}"
        lines.append(f"  {p.index}) {col}{p.kind} {on}, {p.u:+.0f} along / {p.v:+.0f} across"
                     + (f", turned {p.yaw:.0f}" if abs(p.yaw) > 0.1 else "") + (f" ({p.note})" if p.note else ""))
    if bp.needs:
        lines.append("  Needs: " + ", ".join(f"{n} {k}" for k, n in bp.needs.items()))
    for n in bp.notes:
        lines.append(f"  Note: {n}")
    for pr in bp.problems:
        lines.append(f"  PROBLEM: {pr}")
    return "\n".join(lines)


def _call(fn, *args, **kw):
    """Call fn with the keyword arguments it accepts."""
    try:
        ps = inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return fn(*args, **kw)
    if any(p.kind == p.VAR_KEYWORD for p in ps.values()):
        return fn(*args, **kw)
    return fn(*args, **{k: v for k, v in kw.items() if k in ps})


def design(goal: Goal, scene: Scene, ctx: Ctx, origin=None) -> Blueprint:
    """structures.design when the language agent's module is there, else simple_design."""
    try:
        from . import structures as S
    except ImportError:
        S = None
    if S is not None and hasattr(S, "design"):
        lim = S.default_limits(ctx.cfg) if hasattr(S, "default_limits") else ctx.tl
        args = {"goal": goal, "inventory": list(scene.bricks), "kinds_cfg": ctx.kinds, "limits": lim,
                "origin": origin, "grid": scene.grid}
        try:
            names = list(inspect.signature(S.design).parameters)
        except (TypeError, ValueError):
            names = []
        if all(n in names for n in args):
            return S.design(**args)
        return S.design(*args.values())
    return simple_design(goal, scene, ctx, origin)


def _bp(name: str, goal: Goal, origin, rows: Sequence[dict], needs=None, problems=(), notes=()) -> Blueprint:
    pls = tuple(Placement(index=i, kind=r["kind"], colour=r.get("colour"), u=float(r.get("u", 0.0)),
                          v=float(r.get("v", 0.0)), yaw=float(r.get("yaw", 0.0)), level=int(r.get("level", 0)),
                          base=float(r.get("base", 0.0)), supports=tuple(r.get("supports", ())),
                          note=r.get("note", "")) for i, r in enumerate(rows))
    return Blueprint(name=name, goal=goal, origin=tuple(float(v) for v in origin), placements=pls,
                     needs=dict(needs or {}), problems=tuple(problems), notes=tuple(notes))


def simple_design(goal: Goal, scene: Scene, ctx: Ctx, origin=None) -> Blueprint:
    """A small designer used for practice, for the fixed test, and when buildloop.structures is not there:
    tower (straight up), row and wall (stack bond, one stud gap between bricks), move, rotate."""
    cx, cy = ctx.tl["pr21_xy"]
    o = tuple(origin) if origin is not None else (cx, cy, float(goal.yaw))
    stock = [b for b in scene.bricks if ctx.kc(b.kind).get("stackable", True) and b.kind in ("D2", "D7", "D1")]
    prefer = list(goal.kinds) or ["D7", "D2"]
    probs = []

    def pick_bricks(n):
        out, pool = [], list(stock)
        for i in range(n):
            col = goal.colours[i] if i < len(goal.colours) else (goal.colours[-1] if goal.colours else None)
            c = [b for b in pool if same_colour(col, b.colour)] or ([] if goal.colours else pool)
            c.sort(key=lambda b: (prefer.index(b.kind) if b.kind in prefer else 9))
            if not c:
                return out, f"not enough {col or ''} bricks: need {n}, found {len(out)}".replace("  ", " ")
            out.append(c[0])
            pool.remove(c[0])
        return out, None

    rows = []
    if goal.shape == "tower":
        bs, why = pick_bricks(max(1, goal.height))
        if why:
            probs.append(why)
        bs.sort(key=lambda b: -float(ctx.kc(b.kind).get("H", 0)))          # heavy, tall bricks low
        base = 0.0
        for i, b in enumerate(bs):
            rows.append({"kind": b.kind, "colour": b.colour, "level": i, "base": base,
                         "supports": (i - 1,) if i else ()})
            base += float(ctx.kc(b.kind)["H"])
        if base > ctx.tl["r13_max"] - 150:
            probs.append(f"a tower {base:.0f} mm tall is too tall for the arm to carry a brick over")
    elif goal.shape in ("row", "wall"):
        n, h = max(1, goal.length), max(1, goal.height if goal.shape == "wall" else 1)
        bs, why = pick_bricks(n * h)
        if why:
            probs.append(why)
        if bs:
            L = float(ctx.kc(bs[0].kind)["L"])
            pitch = L + 32.0
            k = 0
            for lvl in range(h):
                for j in range(n):
                    if k >= len(bs):
                        break
                    b = bs[k]
                    base = sum(float(ctx.kc(bs[q].kind)["H"]) for q in range(j, k, n)) if lvl else 0.0
                    rows.append({"kind": b.kind, "colour": b.colour, "u": (j - (n - 1) / 2.0) * pitch, "level": lvl,
                                 "base": base, "supports": (k - n,) if lvl else ()})
                    k += 1
    elif goal.shape in ("move", "rotate"):
        bs, why = pick_bricks(1)
        if why:
            probs.append(why)
        if bs:
            b = bs[0]
            turn = float(goal.extras.get("turn", 90.0 if goal.shape == "rotate" else 0.0))
            if goal.shape == "rotate":
                o = (b.x, b.y, b.yaw)
            rows.append({"kind": b.kind, "colour": b.colour, "yaw": turn, "level": 0, "base": 0.0})
    else:
        probs.append(f"the simple designer can't build a {goal.shape} (buildloop.structures does that)")
    needs: Dict[str, int] = {}
    for r in rows:
        k = f"{r.get('colour') or 'any'} {r['kind']}"
        needs[k] = needs.get(k, 0) + 1
    return _bp(f"{goal.shape}", goal, o, rows, needs, probs,
               notes=("simple designer (stack bond, 32 mm between bricks in a course)",) if goal.shape in
               ("row", "wall") else ())


def note_design(ctx: Ctx, bp: Blueprint, scene: Scene) -> None:
    """Remember, by position (find's ids change from look to look), which brick a placement must use (structures
    writes "pick=<id>" in the note for rotate / move / unstack) and which bricks belong to a structure that was
    already there (goal.on_existing: "add an arch")."""
    import re
    for p in bp.placements:
        mm = re.search(r"\bpick=([^;\s]+)", p.note or "")
        if mm:
            b = next((o for o in scene.bricks if o.id == mm.group(1)), None)
            if b is not None:
                ctx.pick_near[p.index] = (b.x, b.y)
    if bp.goal is not None and bp.goal.on_existing:
        try:
            from . import structures as S
            for g in S.structures_in(S.usable(scene.bricks, ctx.kinds["kinds"]), ctx.kinds["kinds"]):
                ctx.existing += [(b.x, b.y, b.kind) for b in g]
        except (ImportError, AttributeError):
            pass


def spec_step(bp: Blueprint, index: int, pick_id: str) -> dict:
    """The brickplan.plan_build spec for ONE placement: structures.to_spec_step when it is there."""
    try:
        from . import structures as S
        if hasattr(S, "to_spec_step"):
            spec = S.to_spec_step(bp, index, {index: pick_id})
            spec = dict(spec)
            spec["placements"] = [dict(p) for p in spec["placements"]]
            spec["placements"][-1]["pick"] = pick_id
            return spec
    except ImportError:
        pass
    p = next(q for q in bp.placements if q.index == index)
    ox, oy, oyaw = bp.origin
    return {"name": f"{bp.name}: placement {index}", "origin": {"x": ox, "y": oy, "yaw": oyaw},
            "surface": "sheet" if bp.surface != "baseplate" else "baseplate",
            "placements": [{"kind": p.kind, "colour": p.colour, "at": [p.u, p.v], "yaw": p.yaw, "pick": pick_id}]}


# ------------------------------------------------------------------ the world from a look
def _built_seen(m, built: Dict[int, str]) -> Dict[str, int]:
    """seen brick id -> placement index, for built placements the match found."""
    out = {}
    for i in built:
        e = E._entry(m, i)
        if e is not None and E._get(e, "status") == "present" and not E._get(e, "inferred", False) \
                and E._get(e, "brick_id"):
            out[E._get(e, "brick_id")] = i
    return out


def world_from_scene(scene: Scene, ctx: Ctx, bp: Optional[Blueprint] = None, built: Optional[Dict[int, str]] = None,
                     m=None) -> BP.World:
    """brickplan's World from a look.  Bricks built into the structure are `fixed` (never picked, never in the
    way of a placement) and sit at their blueprint pose (stud-true); built bricks the cameras can't see (under
    others) are added at their blueprint pose too."""
    built = built or {}
    up = _up(scene)
    seen_built = _built_seen(m, built) if bp is not None else {}
    if bp is not None and built and m is None:
        for i in built:                         # no match: the nearest brick of the kind at the target's height
            p = _pl(bp, i)
            tx, ty, _, ttop = E.target_pose(bp, p, ctx.kinds)
            b, _ = E.nearest(scene, tx, ty, p.kind, None, exclude=seen_built, within=12.0)
            if b is not None and abs(b.top - up - ttop) <= 12.0:
                seen_built[b.id] = i
    rows = []
    for b in scene.bricks:
        k = ctx.kc(b.kind)
        if not k or b.kind == "D5":
            continue
        row = {"id": b.id, "kind": b.kind, "colour": b.colour, "x": b.x, "y": b.y, "yaw": b.yaw,
               "base": max(0.0, b.top - up - float(k["H"])), "conf": b.conf}
        if b.id in seen_built:
            p = _pl(bp, seen_built[b.id])
            tx, ty, tyaw, ttop = E.target_pose(bp, p, ctx.kinds)
            # a built brick was judged placed where it should be (on the brick(s) under it), so the World keeps
            # the structure as designed and stud-true; how far it really is off goes into the next brick's aim
            # (_follow), not into the World
            row.update(x=tx, y=ty, yaw=tyaw)
            if abs((b.top - up) - ttop) <= E.PLACED_TOP:
                row["base"] = p.base
            row["fixed"] = True
        if any(math.hypot(b.x - ex, b.y - ey) < 8.0 and b.kind == ek for ex, ey, ek in ctx.existing):
            row["fixed"] = True                 # part of the structure that was there before ("add an arch")
        rows.append(row)
    for i in built:
        if i not in seen_built.values() and bp is not None:
            p = _pl(bp, i)
            tx, ty, tyaw, _ = E.target_pose(bp, p, ctx.kinds)
            rows.append({"id": f"built_{i}", "kind": p.kind, "colour": p.colour or "?", "x": tx, "y": ty, "yaw": tyaw,
                         "base": p.base, "fixed": True})
    return BP.World.from_bricks(rows, ctx.cfg, ctx.kinds, s2r=ctx.s2r, speed=ctx.speed, turn_h=ctx.turn_h,
                                z_ref=float(ctx.tl["pr21_z"]) + up)


def _pl(bp: Blueprint, i: int) -> Placement:
    return next(q for q in bp.placements if q.index == i)


def _covered(b: SeenBrick, scene: Scene, ctx: Ctx) -> bool:
    """Something stands on b."""
    k = ctx.kc(b.kind)
    fp = BP.rect(b.x, b.y, b.yaw, float(k.get("L", 0)), float(k.get("W", 0)))
    for o in scene.bricks:
        if o.id == b.id:
            continue
        ko = ctx.kc(o.kind)
        if not ko:
            continue
        if o.top - float(ko["H"]) >= b.top - 3.0 and \
                BP.overlap_area(fp, BP.rect(o.x, o.y, o.yaw, float(ko["L"]), float(ko["W"]))) > 50.0:
            return True
    return False


def _in_box(ctx: Ctx, x: float, y: float, margin: float = 20.0) -> bool:
    bx, by = ctx.tl["box"]["x"], ctx.tl["box"]["y"]
    return bx[0] + margin <= x <= bx[1] - margin and by[0] + margin <= y <= by[1] - margin


def choose_brick(scene: Scene, p: Placement, bp: Blueprint, built: Dict[int, str], ctx: Ctx, m=None,
                 avoid: Sequence[str] = ()) -> Optional[SeenBrick]:
    """The brick for placement p: the right kind and colour, not built into the structure, nothing on it, inside
    the arm's box.  A brick already near the target (a retry) first; a position hint (goal.extras["pick_near"])
    next; else the nearest to the target."""
    tx, ty, _, _ = E.target_pose(bp, p, ctx.kinds)
    taken = set(_built_seen(m, built)) | set(built.values())
    hint = ctx.pick_near.get(p.index)
    if hint is None and bp.goal is not None:
        hint = ((bp.goal.extras or {}).get("pick_near") or {}).get(p.index)
    y_lim = min(ctx.pole_y_max, ctx.real_y_max if ctx.mode == "real" else 1e9) - REAL_Y_MARGIN
    y_ok = (lambda b: b.y <= y_lim)
    c = [b for b in scene.bricks if b.id not in taken and b.id not in avoid and b.kind == p.kind
         and same_colour(p.colour, b.colour) and _in_box(ctx, b.x, b.y) and y_ok(b)
         and not any(math.hypot(b.x - ex, b.y - ey) < 8.0 and b.kind == ek for ex, ey, ek in ctx.existing)
         and (not _covered(b, scene, ctx))]
    if not c:
        return None
    # never a brick that IS a built placement (when the match could not say which brick it is)
    up = _up(scene)
    for i in built:
        q = _pl(bp, i)
        qx, qy, _, qtop = E.target_pose(bp, q, ctx.kinds)
        c = [b for b in c if not (b.kind == q.kind and math.hypot(b.x - qx, b.y - qy) < 8.0
                                  and abs(b.top - up - qtop) < 12.0)]
    if not c:
        return None
    near = [b for b in c if math.hypot(b.x - tx, b.y - ty) <= 25.0]
    if near:
        return min(near, key=lambda b: math.hypot(b.x - tx, b.y - ty))
    if hint:
        return min(c, key=lambda b: math.hypot(b.x - hint[0], b.y - hint[1]))
    return min(c, key=lambda b: math.hypot(b.x - tx, b.y - ty))


def choose_grip(b: SeenBrick, scene: Scene, ctx: Ctx, alt: int = 0) -> Grip:
    try:
        from .grasp import choose_grip as cg
        g = _call(cg, b, ctx.kc(b.kind), [o for o in scene.bricks if o.id != b.id], kinds=ctx.kinds)
    except ImportError:
        g = Grip()
    if alt:                                   # the doctor asked for another grip: along the brick's length
        L = float(ctx.kc(b.kind).get("L", 64.0))
        room = max(0.0, min(10.0, L / 2.0 - 21.0 - 12.0))
        g = replace(g, du=g.du + (room if alt % 2 else -room), reason=f"alternate grip {alt}")
    return g


def _follow(bp: Blueprint, p: Placement, m, ctx: Ctx) -> Tuple[float, float, float]:
    """How far the brick(s) p sits on were seen off their targets (p follows them, capped): dx, dy, dyaw."""
    if not p.supports or m is None:
        return 0.0, 0.0, 0.0
    ds = []
    for s in p.supports:
        e = E._entry(m, s)
        if e is not None and E._get(e, "status") == "present" and not E._get(e, "inferred", False) \
                and E._get(e, "dx") is not None:
            ds.append((float(E._get(e, "dx")), float(E._get(e, "dy")), float(E._get(e, "err_yaw") or 0.0)))
    if not ds:
        return 0.0, 0.0, 0.0
    fx, fy = sum(d[0] for d in ds) / len(ds), sum(d[1] for d in ds) / len(ds)
    fa = max(-FOLLOW_YAW_CAP, min(FOLLOW_YAW_CAP, sum(d[2] for d in ds) / len(ds)))
    L = math.hypot(fx, fy)
    if L > FOLLOW_CAP:
        fx, fy = fx * FOLLOW_CAP / L, fy * FOLLOW_CAP / L
    return fx, fy, fa


# ------------------------------------------------------------------ free spots and taking bricks off
def sheet_area(ctx: Ctx) -> Tuple[float, float, float, float]:
    fa = getattr(ctx.eyes, "free_area", None)
    if callable(fa):
        try:
            return tuple(fa())
        except Exception:                      # noqa: BLE001
            pass
    cx, cy = ctx.tl["pr21_xy"]
    bx, by = ctx.tl["box"]["x"], ctx.tl["box"]["y"]
    return max(cx - 180, bx[0] + 20), min(cx + 180, bx[1] - 20), max(cy - 125, by[0] + 20), min(cy + 125, by[1] - 20)


def plate_area(ctx: Ctx, margin: float = 40.0) -> Tuple[float, float, float, float]:
    """The plate inside TOUCH2's box (bricks parked off the sheet when the sheet is full)."""
    bx, by = ctx.tl["box"]["x"], ctx.tl["box"]["y"]
    pl = ctx.cfg["plate"]
    return (max(bx[0], pl["x_min"]) + margin, min(bx[1], pl["x_max"]) - margin,
            max(by[0], pl["y_min"]) + margin, min(by[1], pl["y_max"]) - margin)


def free_spot(scene: Scene, ctx: Ctx, L: float, W: float, avoid: Sequence = (), clear: float = 15.0,
              spread: bool = True, area=None) -> Optional[Tuple[float, float, float]]:
    """A free (x, y, yaw) on the sheet (or in `area`) for a brick L x W, clear of every brick seen and of `avoid`
    rectangles by `clear` mm, as far as it can be from the bricks and from the spots used lately (spread)."""
    x0, x1, y0, y1 = area or sheet_area(ctx)
    y_top = min(ctx.pole_y_max, ctx.real_y_max if ctx.mode == "real" else 1e9) - REAL_Y_MARGIN
    y1 = min(y1, y_top)
    obst = []
    for b in scene.bricks:
        k = ctx.kc(b.kind)
        if k:
            obst.append(BP.rect(b.x, b.y, b.yaw, float(k["L"]), float(k["W"]), clear))
    obst += [BP.rect(*a) if len(a) == 5 else a for a in avoid]
    best = None
    step = 16.0
    xs = [x0 + i * step for i in range(int((x1 - x0) / step) + 1)]
    ys = [y0 + i * step for i in range(int((y1 - y0) / step) + 1)]
    for yaw in (0.0, 90.0):
        for x in xs:
            for y in ys:
                fp = BP.rect(x, y, yaw, L, W)
                if any(not (x0 - 1 <= px <= x1 + 1 and y0 - 1 <= py <= y1 + 1) for px, py in fp):
                    continue
                if any(BP.overlap_area(fp, o) > 0.5 for o in obst):
                    continue
                d_b = min([math.hypot(x - sum(q[0] for q in o) / 4, y - sum(q[1] for q in o) / 4) for o in obst]
                          + [400.0])
                d_s = min([math.hypot(x - s[0], y - s[1]) for s in ctx.recent_spots[-4:]] + [400.0]) if spread \
                    else 400.0
                score = min(d_b, 200.0) + 0.5 * min(d_s, 200.0) + ctx.rng.random()
                if best is None or score > best[0]:
                    best = (score, x, y, yaw)
    if best is None:
        return None
    ctx.recent_spots.append((best[1], best[2]))
    return best[1], best[2], best[3]


def take_off(ctx: Ctx, scene: Scene, brick: SeenBrick, bp: Optional[Blueprint] = None,
             built: Optional[Dict[int, str]] = None, why: str = "take off") -> Tuple[bool, Optional[Scene]]:
    """Move `brick` to a free spot (clear the build area, undo, repair).  Returns (ok, fresh scene)."""
    k = ctx.kc(brick.kind)
    avoid = []
    if bp is not None:                         # keep clear of the whole structure's footprint
        for p in bp.placements:
            tx, ty, tyaw, _ = E.target_pose(bp, p, ctx.kinds)
            kp = ctx.kc(p.kind)
            avoid.append(BP.rect(tx, ty, tyaw, float(kp.get("L", 0)), float(kp.get("W", 0)), 15.0))
    spot = free_spot(scene, ctx, float(k["L"]), float(k["W"]), avoid)
    if spot is None:
        spot = free_spot(scene, ctx, float(k["L"]), float(k["W"]), avoid, area=plate_area(ctx))
        if spot is not None:
            ctx.note(f"the sheet is full: putting {brick.id} on the plate off the sheet at ({spot[0]:.0f}, "
                     f"{spot[1]:.0f}) (the cameras may not see it there)")
    if spot is None:
        ctx.tell(f"No free spot on the sheet or the plate to put {brick.id} on.")
        return False, scene
    m = _match(scene, bp, built or {}, ctx) if bp is not None else None
    w = world_from_scene(scene, ctx, bp, built, m)
    try:
        bb = next(b for b in w.bricks if b.id == brick.id)
        bb.fixed = False
        start = BP._snapshot(w)
        w.transfer(bb, spot[0], spot[1], spot[2], why=why)
        plan = BP.finish(w, f"buildloop {why} {brick.id}", start, park=_ends_parked(ctx))
    except (BP.BrickPlanError, StopIteration) as e:
        ctx.tell(f"Can't plan taking {brick.id} off: {e}")
        return False, scene
    ex = hands_execute(ctx, plan, f"{why} {brick.id}")
    ctx.session.event("take_off", brick=brick.id, to=spot, ok=ex.ok, reason=ex.reason, plan=ex.plan_path)
    if not ex.ok:
        ctx.tell(f"Taking {brick.id} off didn't run: {ex.reason}")
        if ctx.halted:
            raise BuildStop(ctx.halted)
        return False, scene
    if not _ends_parked(ctx):
        park(ctx)
    sc = _predict(scene, plan) if ctx.mode == "dry" else look_retry(ctx, f"after {why}")
    ctx.note(f"took {brick.id} off to ({spot[0]:.0f}, {spot[1]:.0f})")
    return True, sc


def _ends_parked(ctx: Ctx) -> bool:
    return bool(getattr(ctx.hands, "plan_ends_parked", False))


def _predict(scene: Scene, plan: dict) -> Scene:
    """Dry mode: the scene as the plan says it will be (nothing moved for real)."""
    after = {r["id"]: r for r in (plan.get("bricks") or {}).get("after", [])}
    up = _up(scene)
    out = []
    for b in scene.bricks:
        r = after.get(b.id)
        if r is None:
            out.append(b)
        else:
            out.append(replace(b, x=float(r["x"]), y=float(r["y"]), yaw=float(r["yaw"]), top=float(r["top"]) + up))
    return replace(scene, bricks=tuple(out), t=time.time())


# ------------------------------------------------------------------ one placement
def plan_placement(ctx: Ctx, bp: Blueprint, p: Placement, scene: Scene, built: Dict[int, str], m) \
        -> Tuple[Optional[dict], Optional[SeenBrick], dict]:
    """Plan ONE placement on a World made from `scene`.  Returns (plan, brick, info); plan None = refused, the
    reason in info["why"].  Clears unused bricks out of the build area first (they are moved to free spots)."""
    info: Dict[str, object] = {}
    for clear_round in range(3):
        b = choose_brick(scene, p, bp, built, ctx, m)
        if b is None:
            col = f"{p.colour} " if p.colour else ""
            info["why"] = f"no free {col}{p.kind} brick seen (not built in, nothing on top, inside the box)"
            return None, None, info
        grip = choose_grip(b, scene, ctx, ctx.alt_grip.get(p.index, 0))
        if grip.score <= 0.0:
            info["why"] = f"no good grip on {b.id}: {grip.reason}"
            return None, b, info
        corr = ctx.memory.place(p.kind, p.level)
        pc = ctx.memory.pick(p.kind)
        if ctx.servo:                          # the camera servo puts the cup where it is aimed: no learnt aim
            corr = replace(corr, dx=0.0, dy=0.0, dyaw=0.0)
            pc = replace(pc, dx=0.0, dy=0.0)
        fx, fy, fa = _follow(bp, p, m, ctx)
        w = world_from_scene(scene, ctx, bp, built, m)
        spec = spec_step(bp, p.index, b.id)
        pl = spec["placements"][-1]
        aim = [corr.dx + fx, corr.dy + fy, corr.dyaw + fa]
        pl.update(aim=[round(v, 2) for v in aim], press=round(w.press + corr.press, 2),
                  pick_press=round(w.press + pc.press, 2), pick_aim=[round(pc.dx, 2), round(pc.dy, 2)],
                  grip=[grip.du, grip.dv])
        if abs(fx) > 0.05 or abs(fy) > 0.05:   # judged against where it should be on the brick(s) under it
            tx, ty, tyaw, ttop = E.target_pose(bp, p, ctx.kinds)
            info["want"] = (tx + fx, ty + fy, tyaw + fa, ttop)
        info.update(brick=b.id, grip={"du": grip.du, "dv": grip.dv, "score": grip.score, "reason": grip.reason},
                    corr=corr.as_dict(), pick_corr=pc.as_dict(), follow=[round(fx, 2), round(fy, 2), round(fa, 2)],
                    aim=pl["aim"],
                    press=pl["press"], spec=spec)
        try:                                     # (built bricks are already fixed in w; this is belt and braces)
            from . import structures as S
            S.mark_built(w, list(spec.get("built") or []) + [str(v) for v in built.values()])
        except (ImportError, AttributeError):
            pass
        try:
            plan = BP.plan_build(w, spec, park=_ends_parked(ctx))
            return plan, b, info
        except BP.BrickPlanError as e:
            msg = str(e)
            blocker = None
            if "is in the build area" in msg:
                bid = msg.split(": ", 1)[-1].split(" is in the build area")[0]
                blocker = next((o for o in scene.bricks if o.id == bid), None)
            if blocker is None or clear_round == 2:
                info["why"] = msg
                return None, b, info
            ctx.tell(f"{blocker.colour} {blocker.kind} ({blocker.id}) is in the way: moving it off first.")
            ok, sc = take_off(ctx, scene, blocker, bp, built, why="clear the site")
            if not ok or sc is None:
                info["why"] = msg
                return None, b, info
            scene = sc
            m = _match(scene, bp, built, ctx)
            info["scene"] = scene
    info["why"] = "could not clear the build area"
    return None, None, info


def do_step(ctx: Ctx, bp: Blueprint, p: Placement, scene: Scene, built: Dict[int, str], attempt: int) \
        -> Tuple[StepResult, Optional[Scene], dict]:
    """Plan, execute, look, judge one placement.  Returns (result, scene after, info)."""
    t0 = time.monotonic()
    m = _match(scene, bp, built, ctx)
    plan, b, info = plan_placement(ctx, bp, p, scene, built, m)
    scene = info.pop("scene", scene)
    ctx.session.event("plan", placement=p.index, attempt=attempt, ok=plan is not None,
                      **{k: v for k, v in info.items() if k != "spec"}, spec=info.get("spec"))
    if plan is None:
        return StepResult(p.index, info.get("brick") or "", "refused", attempt=attempt, note=str(info.get("why")),
                          secs=round(time.monotonic() - t0, 2)), scene, info
    ctx.n_plans += 1
    label = f"{ctx.task} p{p.index} a{attempt} {b.id}"
    ex = hands_execute(ctx, plan, label, placement=p.index, attempt=attempt)
    if not ex.ok:
        out = "move_failed" if ctx.halted else "refused"     # a refusal = nothing was sent; else the arm stopped
        return StepResult(p.index, b.id, out, attempt=attempt, plan_path=ex.plan_path, log_path=ex.log_path,
                          note=ex.reason, secs=round(time.monotonic() - t0, 2)), scene, info
    if not _ends_parked(ctx):
        park(ctx)
    res, after = look_and_judge(ctx, bp, p, scene, built, b.id, attempt, plan, ex.plan_path, t0,
                                want=info.get("want"))
    return res, after, info


def look_and_judge(ctx: Ctx, bp: Blueprint, p: Placement, before: Scene, built: Dict[int, str], picked: str,
                   attempt: int, plan: Optional[dict] = None, plan_path: str = "", t0: Optional[float] = None,
                   want=None) -> Tuple[StepResult, Optional[Scene]]:
    """Look after a step and judge it; when the cameras give nothing usable, park and look again (2 more times)."""
    t0 = time.monotonic() if t0 is None else t0
    res, after = None, None
    for k in range(1 + D.MAX_RELOOK):
        if ctx.mode == "dry" and plan is not None:
            after = _predict(before, plan)
        else:
            after = look(ctx, f"after placement {p.index}" + (f" (again {k})" if k else ""))
        mb = dict(built)
        mb[p.index] = picked
        m = _match(after, bp, mb, ctx) if after is not None else None
        res = E.judge(p, bp, before, after, m, picked, built=built, attempt=attempt, kinds_cfg=ctx.kinds,
                      plan_path=plan_path, secs=round(time.monotonic() - t0, 2), want=want)
        if res.outcome != "not_seen":
            break
        ctx.note(f"placement {p.index}: not seen after the step, parking and looking again")
        park(ctx)
    return res, after


def _record(ctx: Ctx, r: StepResult, p: Placement, action: Optional[D.Action], info: dict) -> None:
    ctx.results.append(r)
    ctx.session.event("result", **{k: getattr(r, k) for k in r.__dataclass_fields__}, kind_=p.kind, level=p.level,
                      robot_loop=E.to_robot_loop(r), cause=E.TEAMLOOP_CAUSE.get(r.outcome),
                      action=action.as_dict() if action else None)
    aim = info.get("aim") or [None, None]
    ctx.session.row(task=ctx.task, placement=p.index, kind=p.kind, level=p.level, brick_id=r.brick_id,
                    attempt=r.attempt, outcome=r.outcome, err_xy=r.err_xy, err_yaw=r.err_yaw, err_top=r.err_top,
                    dx=r.dx, dy=r.dy, aim_dx=aim[0], aim_dy=aim[1], press=info.get("press"), secs=r.secs,
                    action=action.kind if action else "", note=r.note)


def _learn(ctx: Ctx, r: StepResult, p: Placement, info: dict) -> Optional[dict]:
    """Nudge the place correction for kind@level from a measured landing (seen - wanted, wanted = the target
    plus how far the bricks under it were off)."""
    if not ctx.learn or r.dx is None or r.outcome not in ("placed", "misplaced", "not_seated"):
        return None
    if r.err_xy is not None and r.err_xy > 30.0:
        return None                           # that's not an aim error (it slid or fell): don't learn it
    fx, fy = (0.0, 0.0) if info.get("want") else tuple((info.get("follow") or (0.0, 0.0))[:2])   # relative
    ey = None if r.err_yaw is None or abs(r.err_yaw) > 20 else r.err_yaw
    return ctx.memory.learn_place(p.kind, p.level, r.dx - fx, r.dy - fy, ey,
                                  why=f"{ctx.task} placement {p.index} attempt {r.attempt}: {r.outcome}")


def _seat(ctx: Ctx, bp: Blueprint, p: Placement, scene: Scene, built: Dict[int, str], brick_id: str) \
        -> Tuple[bool, str]:
    """Re-seat push on the brick just placed (it sits on its studs)."""
    mb = dict(built)
    mb[p.index] = brick_id
    m = _match(scene, bp, mb, ctx)
    e = E._entry(m, p.index)
    bid = E._get(e, "brick_id") or brick_id
    w = world_from_scene(scene, ctx, bp, built, m)
    try:
        plan = BP.plan_seat(w, bid, push=3.0, press=w.press + ctx.memory.place(p.kind, p.level).press,
                            park=_ends_parked(ctx))
    except BP.BrickPlanError as e:
        return False, str(e)
    ex = hands_execute(ctx, plan, f"{ctx.task} p{p.index} re-seat {bid}")
    if not ex.ok and ctx.halted:
        raise BuildStop(ctx.halted)
    ctx.session.event("reseat", placement=p.index, brick=bid, ok=ex.ok, reason=ex.reason, plan=ex.plan_path)
    if ex.ok and not _ends_parked(ctx):
        park(ctx)
    return ex.ok, ex.reason


def _apply_fix(ctx: Ctx, a: D.Action, p: Placement) -> List[str]:
    done = []
    f = a.fix
    if f.get("press_place"):
        r = ctx.memory.raise_press(p.kind, p.level, float(f["press_place"]), why=a.why)
        if r:
            done.append(f"place press for {p.kind}@{p.level} now {r['after']:.0f} mm extra")
    if f.get("press_pick"):
        r = ctx.memory.raise_press(p.kind, None, float(f["press_pick"]), why=a.why)
        if r:
            done.append(f"pick press for {p.kind} now {r['after']:.0f} mm extra")
    if f.get("alt_grip"):
        ctx.alt_grip[p.index] = ctx.alt_grip.get(p.index, 0) + 1
        done.append("another grip")
    if f.get("slow"):
        ctx.speed = SLOW_SPEED
        done.append(f"slower carry ({SLOW_SPEED:.0f} %)")
    return done


# ------------------------------------------------------------------ a whole blueprint
def build_blueprint(ctx: Ctx, bp: Blueprint, scene: Scene, built: Optional[Dict[int, str]] = None,
                    order: Optional[Sequence[int]] = None, max_steps: int = 60, wants: Optional[dict] = None) -> dict:
    """Build every placement of bp (in blueprint order), closed loop.  Returns {"ok", "stopped", "why", "built",
    "results", "scene"}."""
    built = dict(built or {})
    order = list(order or [p.index for p in bp.placements])
    attempts: Dict[int, int] = {i: 0 for i in order}
    reseats: Dict[int, int] = {}
    relooks: Dict[int, int] = {}
    hist: List[StepResult] = []
    k, steps, stopped, why = 0, 0, False, ""
    while k < len(order):
        i = order[k]
        p = _pl(bp, i)
        if i in built:
            k += 1
            continue
        steps += 1
        if steps > max_steps:
            stopped, why = True, f"more than {max_steps} steps: stopping"
            break
        # already there (e.g. the base of a practice stack, or a resumed build)?
        m = _match(scene, bp, built, ctx)
        e = E._entry(m, i)
        if e is not None and E._get(e, "ok") and E._get(e, "status") == "present" and not E._get(e, "inferred") \
                and E._get(e, "brick_id") not in built.values():
            built[i] = E._get(e, "brick_id")
            ctx.note(f"placement {i}: a {p.kind} is already there ({E._get(e, 'err_xy')} mm): counted as built")
            ctx.session.event("already_there", placement=i, brick=built[i])
            k += 1
            continue
        if attempts[i] >= ctx.max_attempts:
            stopped, why = True, f"placement {i} used all {ctx.max_attempts} attempts"
            ctx.tell(f"Placement {i} didn't work in {ctx.max_attempts} tries. Stopping.")
            break
        attempts[i] += 1
        ctx.note(f"placement {i} ({p.colour or ''} {p.kind} level {p.level}), attempt {attempts[i]}")
        ctx.expect_tops = [E.target_pose(bp, _pl(bp, q), ctx.kinds)[3] for q in list(built) + [i]]
        want = (wants or {}).get(i)
        if want is None:
            r, after, info = do_step(ctx, bp, p, scene, built, attempts[i])
        else:                                   # practice: judged against a given pose
            r, after, info = _do_step_want(ctx, bp, p, scene, built, attempts[i], want)
        learnt = _learn(ctx, r, p, info)
        tx, ty, _, _ = E.target_pose(bp, p, ctx.kinds)
        a = D.after_step(r, hist, where=(tx, ty), relooks=relooks.get(i, 0), reseats=reseats.get(i, 0),
                         row_history=ctx.results)
        a = session_stop(ctx, r, a)
        if learnt and r.outcome in ("misplaced", "placed") and r.err_xy and r.err_xy > 1.5:
            moved = math.hypot(learnt["after"]["dx"] - learnt["before"]["dx"],
                               learnt["after"]["dy"] - learnt["before"]["dy"])
            d = D.direction(r.dx, r.dy, tx, ty)
            times = sum(1 for h in hist if h.placement == i and h.outcome == "misplaced") + 1
            a.diagnosis = (f"Placement {i} landed {r.err_xy:.0f} mm {d}" + (f" ({times} times)" if times > 1 else "")
                           + f": corrected the place target by {moved:.1f} mm.")
        hist.append(r)
        _record(ctx, r, p, a, info)
        fixes = _apply_fix(ctx, a, p)
        ctx.tell(a.why + (f" ({'; '.join(fixes)})" if fixes else ""))
        if a.diagnosis:
            ctx.note("DIAGNOSIS: " + a.diagnosis)
        if after is not None:
            scene = after
        if a.kind == "next":
            mb = dict(built)
            mb[i] = r.brick_id
            m2 = _match(scene, bp, mb, ctx)
            e2 = E._entry(m2, i)
            built[i] = (E._get(e2, "brick_id") if e2 is not None and E._get(e2, "brick_id") else r.brick_id)
            k += 1
        elif a.kind == "stop":
            stopped, why = True, a.why
            break
        elif a.kind == "relook":
            relooks[i] = relooks.get(i, 0) + 1
            park(ctx)
            sc = look_retry(ctx, f"re-look for placement {i}")
            if sc is None:
                stopped, why = True, "the cameras give no usable picture"
                break
            scene = sc
        elif a.kind == "reseat":
            reseats[i] = reseats.get(i, 0) + 1
            ok, msg = _seat(ctx, bp, p, scene, built, r.brick_id)
            if not ok:
                ctx.tell(f"The re-seat push didn't run: {msg}")
                continue
            r2, after2 = look_and_judge(ctx, bp, p, scene, built, r.brick_id, attempts[i],
                                        want=want or info.get("want"))
            r2 = replace(r2, note=("after a re-seat push; " + r2.note).strip("; "))
            a2 = D.after_step(r2, hist, where=(tx, ty), relooks=relooks.get(i, 0), reseats=reseats.get(i, 0),
                              row_history=ctx.results)
            a2 = session_stop(ctx, r2, a2)
            hist.append(r2)
            _record(ctx, r2, p, a2, {})
            ctx.tell("After the push: " + a2.why)
            if after2 is not None:
                scene = after2
            if a2.kind == "next":
                built[i] = r2.brick_id
                k += 1
            elif a2.kind == "stop":
                stopped, why = True, a2.why
                break
            else:
                _apply_fix(ctx, a2, p)
        elif a.kind == "repair":
            park(ctx)
            sc = look_retry(ctx, "fresh look for a repair")
            if sc is None:
                stopped, why = True, "the cameras give no usable picture"
                break
            scene = sc
            k_new, scene, ok = repair(ctx, bp, scene, built, order)
            if not ok:
                stopped, why = True, "the repair could not be planned"
                break
            k = min(k, k_new)
        # retry: loop again with the fresh scene
    if ctx.learn:
        ctx.memory.save(ctx.session.name)
    complete = all(i in built for i in order)
    return {"ok": complete and not stopped, "stopped": stopped, "why": why, "built": built, "results": hist,
            "scene": scene}


def session_stop(ctx: Ctx, r: StepResult, a: D.Action) -> D.Action:
    """The session-wide stop rule every mode shares (review B2): a failed real run or park (ctx.halted), or, in
    real mode, 3 failed steps in the session.  Turns the doctor's action into a stop when it applies."""
    if a.kind == "stop":
        return a
    if ctx.halted:
        return D.Action("stop", f"Stopping: {ctx.halted}. Nothing more will move.", diagnosis=ctx.halted)
    if ctx.max_session_failures:
        n = sum(1 for q in ctx.results + [r] if q.outcome in D.FAIL)
        if n >= ctx.max_session_failures:
            return D.Action("stop", f"{n} steps have gone wrong this session. Stopping so you can check the cell.",
                            diagnosis=f"{n} failures in the session (real mode stops at "
                                      f"{ctx.max_session_failures}): stopped.")
    return a


def _do_step_want(ctx, bp, p, scene, built, attempt, want):
    t0 = time.monotonic()
    m = _match(scene, bp, built, ctx)
    plan, b, info = plan_placement(ctx, bp, p, scene, built, m)
    scene = info.pop("scene", scene)
    ctx.session.event("plan", placement=p.index, attempt=attempt, ok=plan is not None,
                      **{k: v for k, v in info.items() if k != "spec"}, spec=info.get("spec"))
    if plan is None:
        return StepResult(p.index, info.get("brick") or "", "refused", attempt=attempt,
                          note=str(info.get("why"))), scene, info
    ex = hands_execute(ctx, plan, f"{ctx.task} p{p.index} a{attempt} {b.id}", placement=p.index, attempt=attempt)
    if not ex.ok:
        out = "move_failed" if ctx.halted else "refused"
        return StepResult(p.index, b.id, out, attempt=attempt, note=ex.reason, plan_path=ex.plan_path), scene, info
    if not _ends_parked(ctx):
        park(ctx)
    r, after = look_and_judge(ctx, bp, p, scene, built, b.id, attempt, plan, ex.plan_path, t0, want=want)
    return r, after, info


def repair(ctx: Ctx, bp: Blueprint, scene: Scene, built: Dict[int, str], order: Sequence[int]) \
        -> Tuple[int, Scene, bool]:
    """After a knock: find the built placements that moved, take every built brick standing on them off (top
    first), and mark them and the moved ones as not built.  Returns (where to restart in `order`, scene, ok)."""
    m = _match(scene, bp, built, ctx)
    rep = E.structure_report(bp, scene, built, m, ctx.kinds)
    st = {r["index"]: r["status"] for r in rep["placements"]}
    moved = [i for i in built if st.get(i) in ("off", "missing")]
    if not moved:
        ctx.tell("The fresh look shows the built bricks are still within tolerance: carrying on.")
        return len(order), scene, True
    above: Dict[int, List[int]] = {}
    for p in bp.placements:
        for s in p.supports:
            above.setdefault(s, []).append(p.index)
    remove, stack = set(), list(moved)
    while stack:
        j = stack.pop()
        for a in above.get(j, []):
            if a in built and a not in remove:
                remove.add(a)
                stack.append(a)
    ctx.tell(f"Repair: placement(s) {', '.join(map(str, sorted(moved)))} moved"
             + (f"; taking off {', '.join(map(str, sorted(remove)))} first." if remove else "."))
    ctx.note("DIAGNOSIS: knocked structure: moved " + str(sorted(moved)) + ", taking off " + str(sorted(remove)))
    for j in sorted(remove, key=lambda q: -order.index(q) if q in order else 0):
        mm = _match(scene, bp, built, ctx)
        e = E._entry(mm, j)
        bid = E._get(e, "brick_id") if e is not None else None
        b = next((o for o in scene.bricks if o.id == bid), None) if bid else None
        if b is None:
            p = _pl(bp, j)
            tx, ty, _, _ = E.target_pose(bp, p, ctx.kinds)
            b, _ = E.nearest(scene, tx, ty, p.kind, None, within=60.0)
        if b is None:
            built.pop(j, None)
            continue
        built.pop(j, None)
        ok, sc = take_off(ctx, scene, b, bp, built, why="repair")
        if not ok or sc is None:
            return 0, scene, False
        scene = sc
    for j in moved:
        built.pop(j, None)
    first = min(order.index(j) for j in list(moved) + list(remove) if j in order)
    return first, scene, True


# ------------------------------------------------------------------ the public loops
def _session(session, say, name_hint=""):
    if session is None:
        session = Session(suffix=name_hint)
    return session


def _parse(text: str):
    from .goal import parse
    return parse(text)


def run_build(text_or_goal, eyes, hands, *, mode: str = "sim", max_attempts_per_step: int = 3, servo: bool = False,
              say: Callable[[str], None] = print, confirm: Optional[Callable[[str], bool]] = None,
              memory: Optional[Memory] = None, session: Optional[Session] = None, learn: bool = True,
              origin=None, cfg=None, kinds=None, built: Optional[Dict[int, str]] = None) -> dict:
    """Build what was asked for (text, a Goal or a Blueprint).  Returns a summary dict:
    {"ok", "status" (built | refused | cancelled | stopped), "why", "blueprint", "built", "results", "metrics",
     "report", "session", "memory_version"}."""
    session = _session(session, say, "build")
    ctx = Ctx(eyes, hands, mode=mode, say=say, memory=memory, session=session, learn=learn,
              max_attempts=max_attempts_per_step, cfg=cfg, kinds=kinds, servo=servo)
    out = {"ok": False, "status": "refused", "why": "", "blueprint": None, "built": {}, "results": [],
           "metrics": {}, "report": None, "session": session.dir, "memory_version": ctx.memory.version}
    ctx.note(f"=== buildloop {mode}: {text_or_goal if isinstance(text_or_goal, str) else type(text_or_goal).__name__}")
    try:
        return _run_build(ctx, out, text_or_goal, mode, confirm, origin, built)
    except BuildStop as e:
        return _stopped(ctx, out, e)
    finally:
        _wrap_up(ctx, confirm)


def _stopped(ctx: Ctx, out: dict, e: Exception) -> dict:
    out.update(ok=False, status="stopped", why=str(e), results=ctx.results, metrics=E.session_metrics(ctx.results),
               memory_version=ctx.memory.version)
    ctx.session.event("stopped", why=str(e))
    ctx.tell(f"Stopped: {e}. Log: {ctx.session.dir}")
    return out


def _wrap_up(ctx: Ctx, confirm) -> None:
    """End of a session, however it ended: keep what was learnt; after a stopped real run, offer the cup-off
    (it runs only after a typed yes)."""
    if ctx.learn and getattr(ctx.memory, "dirty", True):
        try:
            ctx.memory.save(ctx.session.name)
        except OSError as e:
            ctx.note(f"memory not saved: {e}")
    if getattr(ctx.hands, "cup_off_due", False) and hasattr(ctx.hands, "cup_off"):
        ctx.hands.cup_off(confirm)


def _run_build(ctx: Ctx, out: dict, text_or_goal, mode, confirm, origin, built) -> dict:
    session = ctx.session
    # 1. what was asked
    bp = text_or_goal if isinstance(text_or_goal, Blueprint) else None
    goal = None
    if bp is None:
        if isinstance(text_or_goal, Goal):
            goal = text_or_goal
        else:
            try:
                goal = _parse(str(text_or_goal))
            except Exception as e:             # noqa: BLE001 -- goal.ParseError: a sentence to say back
                out["why"] = str(e)
                ctx.tell(str(e))
                return out
        session.event("goal", goal=goal)
    # 2. look (and park first, except in real mode: there the arm moves only after the operator's yes), check
    real = mode == "real"
    if not real:
        park(ctx)
    scene = look_retry(ctx, "start of the build", park_between=not real)
    chk = D.before_session(scene=scene, limits=ctx.tl) if scene is not None else None
    if real and (chk is None or not chk["ok"]):
        q = ("The cameras can't see the sheet properly" + (f" ({'; '.join(chk['problems'])})" if chk else "")
             + ". The arm may be in the way. Park the arm clear of the cameras first (a real move)?")
        ctx.tell(q)
        if not real_gate(ctx, confirm, q):
            out.update(status="cancelled", why="not parked: the cameras can't see the sheet with the arm there")
            return out
        park(ctx)
        scene = look_retry(ctx, "after parking", park_between=False)
        chk = D.before_session(scene=scene, limits=ctx.tl) if scene is not None else None
    if scene is None:
        out["why"] = "The cameras give no usable picture. Check the cameras and the light, then try again."
        ctx.tell(out["why"])
        return out
    session.event("doctor_before", ok=chk["ok"], problems=chk["problems"], warnings=chk["warnings"],
                  summary=chk["summary"])
    for w in chk["warnings"]:
        ctx.note("warning: " + w)
    if not chk["ok"]:
        out["why"] = "Not starting: " + "; ".join(chk["problems"])
        ctx.tell(out["why"])
        return out
    ctx.tell(f"I can see {chk['summary']}.")
    # 3. the design
    if bp is None:
        try:
            bp = design(goal, scene, ctx, origin)
        except Exception as e:                 # noqa: BLE001 -- a design error is a refusal in words
            out["why"] = f"I couldn't work out how to build that: {e}"
            ctx.tell(out["why"])
            return out
    out["blueprint"] = bp
    note_design(ctx, bp, scene)
    session.event("blueprint", blueprint=bp, pick_near=ctx.pick_near, existing=ctx.existing)
    words = describe(bp)
    ctx.tell(words)
    if bp.problems:
        out["why"] = "I can't build that as asked: " + "; ".join(bp.problems)
        ctx.tell(out["why"])
        return out
    y_lim = min(ctx.pole_y_max, ctx.real_y_max if real else 1e9) - REAL_Y_MARGIN
    far = [p.index for p in bp.placements if E.target_pose(bp, p, ctx.kinds)[1] > y_lim]
    if far:                                    # issue #73 handrail (real) and the camera poles (always)
        out["why"] = (f"I can't build that {'on the real arm' if real else 'there'}: brick(s) "
                      f"{', '.join(map(str, far))} would go past Y {y_lim:.0f} ("
                      + ("the +Y handrail limit, issue #73" if real else "the camera poles") + "). Build it nearer "
                      "the robot.")
        ctx.tell(out["why"])
        return out
    needs = dict(bp.needs)
    if not needs:
        for p in bp.placements:
            k = f"{p.colour} {p.kind}" if p.colour else p.kind
            needs[k] = needs.get(k, 0) + 1
    if needs:
        chk2 = D.before_session(scene=scene, limits=ctx.tl, need={k: v for k, v in needs.items()
                                                                  if not k.startswith("any ")})
        if not chk2["ok"]:
            missing = [p for p in chk2["problems"] if "needs" in p]
            if missing:
                out["why"] = "I can't build that with the bricks I see: " + "; ".join(missing)
                ctx.tell(out["why"])
                return out
    if real:
        if not real_gate(ctx, confirm, words):
            out.update(status="cancelled", why="not confirmed")
            ctx.tell("OK, not building it.")
            return out
        park(ctx)                              # after the yes: cup clear, then a fresh look to build from
        fresh = look_retry(ctx, "fresh look after the yes", park_between=False)
        if fresh is None:
            out["why"] = "The cameras give no usable picture after parking: not building."
            ctx.tell(out["why"])
            return out
        scene = fresh
    elif confirm is not None and not confirm(words):
        out.update(status="cancelled", why="not confirmed")
        ctx.tell("OK, not building it.")
        return out
    # 4. build
    res = build_blueprint(ctx, bp, scene, built=built)
    final = res["scene"]
    if ctx.mode != "dry":
        park(ctx)
        final = look_retry(ctx, "end of the build") or final
    rep = E.structure_report(bp, final, res["built"], _match(final, bp, res["built"], ctx), ctx.kinds)
    met = E.session_metrics(ctx.results)
    session.event("structure", report=rep, metrics=met)
    ok = bool(res["ok"] and rep["complete"])          # done only when the cameras see the whole structure
    status = "built" if ok else "stopped"
    why = res["why"] or ("" if ok else f"the cameras see {rep['placed']} of {rep['total']} bricks in place")
    out.update(ok=ok, status=status, why=res["why"], built=res["built"], results=ctx.results, metrics=met,
               report=rep, memory_version=ctx.memory.version)
    out["why"] = why
    ctx.tell(f"{'Done' if ok else 'Stopped'}: {rep['placed']}/{rep['total']} bricks in place"
             + (f", worst {rep['max_err_mm']:.1f} mm off" if rep["max_err_mm"] is not None else "")
             + f". {met['steps']} steps, {met['outcomes']}. Log: {session.dir}")
    return out


# ------------------------------------------------------------------ practice (no prompt): self-training
CURRICULUM = ("rotate", "move", "stack2", "unstack", "wall2")


def _loose(scene: Scene, ctx: Ctx, kinds=("D2", "D7")) -> List[SeenBrick]:
    return [b for b in scene.bricks if b.kind in kinds and not _covered(b, scene, ctx)
            and b.top - _up(scene) - float(ctx.kc(b.kind).get("H", 0)) < 5.0 and _in_box(ctx, b.x, b.y, 40.0)]


def practice_task(task: str, scene: Scene, ctx: Ctx) -> Optional[Tuple[Blueprint, Dict[int, str]]]:
    """A small blueprint for one practice task on the bricks seen, or None if it can't be set up now."""
    g = Goal(shape="custom", text=f"practice {task}")
    loose = _loose(scene, ctx)
    ctx.rng.shuffle(loose)
    if task == "rotate" and loose:
        b = loose[0]
        turn = ctx.rng.choice((90.0, -90.0))
        bp = _bp(f"practice rotate {b.id} {turn:+.0f}", replace(g, extras={"pick_near": {0: (b.x, b.y)}}),
                 (b.x, b.y, b.yaw), [{"kind": b.kind, "colour": b.colour, "yaw": turn}])
        return bp, {}
    if task == "move" and loose:
        b = loose[0]
        k = ctx.kc(b.kind)
        spot = free_spot(scene, ctx, float(k["L"]), float(k["W"]))
        if spot is None:
            return None
        bp = _bp(f"practice move {b.id}", replace(g, extras={"pick_near": {0: (b.x, b.y)}}), spot,
                 [{"kind": b.kind, "colour": b.colour}])
        return bp, {}
    if task == "stack2" and len(loose) >= 2:
        for a in loose:
            ka = ctx.kc(a.kind)
            if not ka.get("studs"):
                continue
            tops = [t for t in loose if t.id != a.id and ctx.kc(t.kind).get("sockets")
                    and float(ctx.kc(t.kind)["L"]) == float(ka["L"])]
            if tops:
                t = tops[0]
                bp = _bp(f"practice stack {t.id} on {a.id}", replace(g, extras={"pick_near": {1: (t.x, t.y)}}),
                         (a.x, a.y, a.yaw),
                         [{"kind": a.kind, "colour": a.colour},
                          {"kind": t.kind, "colour": t.colour, "level": 1, "base": float(ka["H"]), "supports": (0,)}])
                return bp, {}
        return None
    if task == "unstack":
        up = _up(scene)
        stacked = [b for b in scene.bricks if b.kind in ("D2", "D7") and not _covered(b, scene, ctx)
                   and b.top - up - float(ctx.kc(b.kind)["H"]) > 5.0]
        if not stacked:
            return None
        b = stacked[0]
        k = ctx.kc(b.kind)
        spot = free_spot(scene, ctx, float(k["L"]), float(k["W"]))
        if spot is None:
            return None
        bp = _bp(f"practice unstack {b.id}", replace(g, extras={"pick_near": {0: (b.x, b.y)}}), spot,
                 [{"kind": b.kind, "colour": b.colour}])
        return bp, {}
    if task == "wall2" and len(loose) >= 2:
        same = {}
        for b in loose:
            same.setdefault(float(ctx.kc(b.kind)["L"]), []).append(b)
        for L, bs in same.items():
            if len(bs) < 2:
                continue
            W = float(ctx.kc(bs[0].kind)["W"])
            spot = free_spot(scene, ctx, 2 * L + 32.0, W)
            if spot is None:
                return None
            off = (L + 32.0) / 2.0
            bp = _bp("practice wall of 2", replace(g, extras={"pick_near": {0: (bs[0].x, bs[0].y),
                                                                          1: (bs[1].x, bs[1].y)}}), spot,
                     [{"kind": bs[0].kind, "colour": bs[0].colour, "u": -off},
                      {"kind": bs[1].kind, "colour": bs[1].colour, "u": off}])
            return bp, {}
    return None


def run_practice(eyes, hands, n: int = 5, *, mode: str = "sim", say: Callable[[str], None] = print,
                 memory: Optional[Memory] = None, session: Optional[Session] = None, seed: int = 0,
                 max_attempts_per_step: int = 2, cfg=None, kinds=None, servo: bool = False,
                 curriculum: Sequence[str] = CURRICULUM, confirm: Optional[Callable[[str], bool]] = None) -> dict:
    """n practice tasks from the curriculum (in turn; a task that can't be set up now is skipped), each scored and
    learnt from.  Stops on the doctor's stop rules.  Returns {"ok", "tasks": [...], "metrics", "session",
    "memory_version"}."""
    session = _session(session, say, "practice")
    ctx = Ctx(eyes, hands, mode=mode, say=say, memory=memory, session=session, learn=True,
              max_attempts=max_attempts_per_step, cfg=cfg, kinds=kinds, servo=servo, task="practice",
              rng=random.Random(seed))
    if not real_gate(ctx, confirm, f"Practice: {n} small tasks ({', '.join(curriculum)}) with the bricks on the "
                                   f"sheet, each one dry-run first."):
        return {"ok": False, "tasks": [], "metrics": {}, "session": session.dir, "why": "not confirmed"}
    tasks: List[dict] = []
    try:
        return _run_practice(ctx, n, curriculum, tasks)
    except BuildStop as e:
        ctx.tell(f"Practice stopped: {e}")
        session.event("practice_done", tasks=tasks, stopped=str(e))
        return {"ok": False, "tasks": tasks, "metrics": E.session_metrics(ctx.results), "session": session.dir,
                "memory_version": ctx.memory.version, "results": ctx.results, "why": str(e)}
    finally:
        _wrap_up(ctx, confirm)


def _run_practice(ctx: Ctx, n: int, curriculum, tasks: List[dict]) -> dict:
    session = ctx.session
    park(ctx)
    scene = look_retry(ctx, "start of practice")
    if scene is None:
        ctx.tell("The cameras give no usable picture: no practice.")
        return {"ok": False, "tasks": [], "metrics": {}, "session": session.dir, "why": "no picture"}
    chk = D.before_session(scene=scene, limits=ctx.tl)
    if not chk["ok"]:
        ctx.tell("Not starting practice: " + "; ".join(chk["problems"]))
        return {"ok": False, "tasks": [], "metrics": {}, "session": session.dir, "why": "; ".join(chk["problems"])}
    j, skipped, stopped = 0, 0, False
    while len(tasks) < n and skipped < len(curriculum):
        task = curriculum[j % len(curriculum)]
        j += 1
        setup = practice_task(task, scene, ctx)
        if setup is None:
            skipped += 1
            ctx.note(f"practice: {task} can't be set up with the bricks as they are: skipped")
            continue
        skipped = 0
        bp, built = setup
        ctx.task = f"practice {task}"
        ctx.tell(f"Practice {len(tasks) + 1}/{n}: {bp.name}")
        n0 = len(ctx.results)
        res = build_blueprint(ctx, bp, scene, built=built)
        scene = res["scene"] or scene
        rs = ctx.results[n0:]
        ok = res["ok"]
        errs = [r.err_xy for r in rs if r.outcome == "placed" and r.err_xy is not None]
        tasks.append({"task": task, "name": bp.name, "ok": ok, "steps": len(rs),
                      "outcomes": [r.outcome for r in rs], "err_mm": round(max(errs), 2) if errs else None})
        session.event("practice_task", **tasks[-1])
        # one session-wide rule (review B2): a failed real run or park, failures in a row across tasks, the
        # session's failure cap, and in real mode ANY stopped task, end the practice
        if res["stopped"] and (ctx.halted or ctx.mode == "real" or "in a row" in res["why"]
                               or "this session" in res["why"]):
            stopped = True
            ctx.tell("Practice stopped: " + res["why"])
            break
        if res["stopped"]:
            ctx.note("practice task stopped: " + res["why"])
        if ctx.mode != "dry":
            fresh = look_retry(ctx, "between practice tasks")
            scene = fresh or scene
    if ctx.memory.dirty:
        ctx.memory.save(session.name)
    met = E.session_metrics(ctx.results)
    session.event("practice_done", tasks=tasks, metrics=met)
    ctx.tell(f"Practice done: {sum(t['ok'] for t in tasks)}/{len(tasks)} tasks right, step success "
             f"{met.get('step_success')}, memory version {ctx.memory.version}.")
    return {"ok": not stopped, "tasks": tasks, "metrics": met, "session": session.dir,
            "memory_version": ctx.memory.version, "results": ctx.results}


# ------------------------------------------------------------------ the fixed test
def evaluate_session(eyes, hands, runs: int = 3, *, mode: str = "sim", say: Callable[[str], None] = print,
                     memory: Optional[Memory] = None, session: Optional[Session] = None, cfg=None, kinds=None,
                     max_attempts_per_step: int = 1, spot=None, log_file: Optional[str] = None,
                     confirm: Optional[Callable[[str], bool]] = None) -> dict:
    """The fixed test: a tower of 2 (same footprint) `runs` times on the same spot, with the memory FROZEN (no
    learning, one attempt per brick by default), taking both bricks back off after each run.  The stack rate
    (share of runs with both bricks placed) is the memory version's score.  Appended to
    runs/buildloop/evaluations.jsonl."""
    import json
    session = _session(session, say, "evaluate")
    mem = memory if memory is not None else Memory()
    mem.frozen = True
    ctx = Ctx(eyes, hands, mode=mode, say=say, memory=mem, session=session, learn=False,
              max_attempts=max_attempts_per_step, cfg=cfg, kinds=kinds, task="evaluate")
    if not real_gate(ctx, confirm, f"Test: a tower of 2 bricks, {runs} times at the sheet centre, taking them "
                                   f"off again after each run."):
        return {"ok": False, "why": "not confirmed", "session": session.dir}
    rows: List[dict] = []
    stop = {"why": ""}
    try:
        _run_test(ctx, runs, spot, rows, stop)
    except BuildStop as e:
        stop["why"] = str(e)
        ctx.tell(f"Test stopped: {e}")
    finally:
        _wrap_up(ctx, confirm)
    n_ok = sum(r["stacked"] for r in rows)
    met = E.session_metrics(ctx.results)
    out = {"ok": bool(rows) and not stop["why"], "runs": rows,
           "stack_rate": round(n_ok / len(rows), 3) if rows else None, "stopped": stop["why"],
           "memory_version": mem.version, "metrics": met, "session": session.dir, "mode": mode,
           "t": time.strftime("%Y-%m-%d %H:%M:%S")}
    if stop["why"] and stop["why"] != "no picture":
        out["why"] = stop["why"]
    if stop["why"] == "no picture":
        return {"ok": False, "why": "no picture", "session": session.dir}
    log_file = log_file or os.path.join(os.path.dirname(session.dir), "evaluations.jsonl")
    with open(log_file, "a", encoding="utf-8") as f:
        f.write(json.dumps({k: v for k, v in out.items() if k != "metrics"} | {"metrics": met}, default=str) + "\n")
    ctx.tell(f"Test: {n_ok}/{len(rows)} towers of 2 stacked (stack rate {out['stack_rate']}), memory version "
             f"{mem.version}." + (f" Stopped early: {stop['why']}" if stop["why"] else ""))
    return out


def _run_test(ctx: Ctx, runs: int, spot, rows: List[dict], stop: dict) -> None:
    session = ctx.session
    park(ctx)
    scene = look_retry(ctx, "start of the test")
    if scene is None:
        stop["why"] = "no picture"
        return
    cx, cy = ctx.tl["pr21_xy"]
    spot = tuple(spot) if spot is not None else (cx, cy, 0.0)
    for k in range(runs):
        loose = _loose(scene, ctx)
        pair = None
        for a in sorted(loose, key=lambda b: (b.kind != "D2", b.id)):
            tops = [t for t in loose if t.id != a.id and float(ctx.kc(t.kind)["L"]) == float(ctx.kc(a.kind)["L"])
                    and ctx.kc(t.kind).get("sockets")]
            if ctx.kc(a.kind).get("studs") and tops:
                pair = (a, sorted(tops, key=lambda t: t.id)[0])
                break
        if pair is None:
            ctx.tell("The test needs two loose bricks of the same size: stopping the test.")
            break
        a, t = pair
        ka = ctx.kc(a.kind)
        bp = _bp("test tower of 2", Goal(shape="tower", height=2, text="evaluate: tower of 2"), spot,
                 [{"kind": a.kind, "colour": a.colour},
                  {"kind": t.kind, "colour": t.colour, "level": 1, "base": float(ka["H"]), "supports": (0,)}])
        ctx.tell(f"Test run {k + 1}/{runs}: {a.colour} {a.kind} then {t.colour} {t.kind} at "
                 f"({spot[0]:.0f}, {spot[1]:.0f})")
        n0 = len(ctx.results)
        res = build_blueprint(ctx, bp, scene)
        scene = res["scene"] or scene
        if ctx.mode != "dry":
            scene = look_retry(ctx, "after the test run") or scene
        rep = E.structure_report(bp, scene, res["built"], _match(scene, bp, res["built"], ctx), ctx.kinds)
        rs = ctx.results[n0:]
        rows.append({"run": k + 1, "stacked": bool(rep["complete"]), "outcomes": [r.outcome for r in rs],
                     "max_err_mm": rep["max_err_mm"], "score": rep["score"]})
        session.event("test_run", **rows[-1])
        # reset: both bricks back off the spot (top first)
        for j in sorted(res["built"], reverse=True):
            mm = _match(scene, bp, res["built"], ctx)
            e = E._entry(mm, j)
            bid = E._get(e, "brick_id") if e is not None else None
            b = next((o for o in scene.bricks if o.id == bid), None)
            if b is None:
                p = _pl(bp, j)
                b, _ = E.nearest(scene, *E.target_pose(bp, p, ctx.kinds)[:2], p.kind, None, within=60.0)
            if b is not None:
                built_rest = {q: v for q, v in res["built"].items() if q < j}
                ok, sc = take_off(ctx, scene, b, bp, built_rest, why="reset")
                if not ok:                     # review B2: a failed reset ends the test
                    stop["why"] = f"the reset after run {k + 1} failed"
                    return
                scene = sc or scene
                res["built"].pop(j, None)
        if ctx.halted or (res["stopped"] and (ctx.mode == "real" or "in a row" in res["why"]
                                              or "this session" in res["why"])):
            stop["why"] = ctx.halted or res["why"]
            return


# ------------------------------------------------------------------ undo / knock down (the REPL uses these)
def unbuild(eyes, hands, bp: Blueprint, built: Dict[int, str], n: Optional[int] = None, *, mode: str = "sim",
            say: Callable[[str], None] = print, session: Optional[Session] = None, cfg=None, kinds=None,
            confirm: Optional[Callable[[str], bool]] = None) -> dict:
    """Take the last n built bricks (all when n is None) off to free spots, top first."""
    session = _session(session, say, "unbuild")
    ctx = Ctx(eyes, hands, mode=mode, say=say, session=session, learn=False, cfg=cfg, kinds=kinds, task="unbuild",
              memory=Memory(path=None))
    what = ("Taking the last brick off" if n == 1 else "Taking the whole build down") + " to free spots on the sheet."
    if not real_gate(ctx, confirm, what):
        return {"ok": False, "built": dict(built), "why": "not confirmed"}
    holder = {"built": dict(built)}
    try:
        return _unbuild(ctx, bp, holder, n)
    except BuildStop as e:
        ctx.tell(f"Stopped: {e}")
        return {"ok": False, "built": holder["built"], "why": str(e)}
    finally:
        _wrap_up(ctx, confirm)


def _unbuild(ctx: Ctx, bp: Blueprint, holder: dict, n: Optional[int]) -> dict:
    built = holder["built"]
    park(ctx)
    scene = look_retry(ctx, "before taking bricks off")
    if scene is None:
        return {"ok": False, "built": built, "why": "no picture"}
    order = [p.index for p in bp.placements if p.index in built]
    todo = list(reversed(order))[: (len(order) if n is None else n)]
    for j in todo:
        m = _match(scene, bp, built, ctx)
        e = E._entry(m, j)
        bid = E._get(e, "brick_id") if e is not None else None
        b = next((o for o in scene.bricks if o.id == bid), None)
        if b is None:
            p = _pl(bp, j)
            b, _ = E.nearest(scene, *E.target_pose(bp, p, ctx.kinds)[:2], p.kind, None, within=60.0)
        if b is None:
            built.pop(j, None)
            continue
        rest = {q: v for q, v in built.items() if q != j}
        ok, sc = take_off(ctx, scene, b, bp, rest, why="undo")
        if not ok:
            return {"ok": False, "built": built, "why": f"could not take placement {j} off"}
        built.pop(j, None)
        scene = sc or scene
    return {"ok": True, "built": built, "why": ""}
