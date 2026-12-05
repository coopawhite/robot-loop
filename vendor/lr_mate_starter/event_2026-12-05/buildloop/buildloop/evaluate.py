"""Judging what happened (core agent, 5 Dec): one step, a whole structure, a session.

judge(placement, bp, scene_before, scene_after, match_result, picked_id) -> StepResult, outcome one of
types.OUTCOMES:
  placed      within 5 mm (xy), 3 degrees and its top within 5 mm of where the blueprint wants it
  misplaced   there, but further off than that (too low, tilted, or high AND off the grid: re-place, don't push)
  not_seated  within 7 mm, but its top 5..9 mm too high: sitting on its studs; a push seats it
  not_lifted  the picked brick is still where it was
  dropped     the picked brick is neither at the target nor where it was
  knocked     a brick already built into the structure moved more than 5 mm
  not_seen    the cameras gave no usable picture after the step

The team repo's judge (robot-loop robot_loop/domain/judge.py, docs/specs/stacking.md) has placed / not_seated /
not_lifted / dropped (+ move_failed for refused moves), with looser numbers (10 mm, 5 mm top).  to_robot_loop()
gives its word for one of our results, so the team's tables can count ours the same way.
"""
from __future__ import annotations

import math
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from .types import OUTCOMES, Blueprint, Placement, Scene, SeenBrick, StepResult

PLACED_XY = 5.0
PLACED_YAW = 3.0
PLACED_TOP = 5.0         # the team's judge and the cameras' promise (review S5; was 3)
SEAT_MAX = 9.0           # not_seated: 5..9 mm too high (studs are 6.8) AND within SEAT_XY: a push can seat it
SEAT_XY = 7.0            # studs self-align from about 4.75 mm; a push still seats a brick a little further off
KNOCK_MM = 5.0
MOVE_MM = 15.0           # not_lifted only for a brick meant to move further than this
TOP_MATCH = 5.0          # mm: a built brick is recognised at its own top height (knock check)
STILL_MM = 15.0          # robot-loop MOVED_MM: a brick this near where the picked one stood = not lifted

# our outcome -> robot-loop's (domain/judge.py); misplaced and knocked depend on the numbers: see to_robot_loop
ROBOT_LOOP = {"placed": "placed", "misplaced": "dropped", "not_seated": "not_seated", "not_lifted": "not_lifted",
              "dropped": "dropped", "knocked": "placed", "refused": "move_failed", "move_failed": "move_failed",
              "not_seen": None}
# our outcome -> teamloop CAUSES (bundle failure_cause)
TEAMLOOP_CAUSE = {"placed": None, "misplaced": "place_offset", "not_seated": "place_offset", "not_lifted": "seal_fail",
                  "dropped": "drop_in_carry", "knocked": "place_offset", "refused": "move_rejected",
                  "move_failed": "move_rejected", "not_seen": "vision_miss"}


def to_robot_loop(r: StepResult) -> Optional[str]:
    """robot-loop's verdict for our result, using its own thresholds (placed within 10 mm, top within 5 mm)."""
    if r.outcome in ("misplaced", "knocked", "placed", "not_seated") and r.err_xy is not None:
        if r.err_xy <= 10.0 and r.err_top is not None:
            if r.err_top > 5.0:
                return "not_seated"
            if r.err_top >= -5.0:
                return "placed"
        return "dropped"
    return ROBOT_LOOP.get(r.outcome)


# ------------------------------------------------------------------ geometry
def _kinds(kinds_cfg: Optional[dict] = None) -> dict:
    if kinds_cfg is None:
        from realarm.brickplan import load_kinds
        kinds_cfg = load_kinds()
    return kinds_cfg.get("kinds", kinds_cfg)


def wrap(a: float, p: float = 360.0) -> float:
    return (float(a) + p / 2.0) % p - p / 2.0


def target_pose(bp: Blueprint, p: Placement, kinds_cfg: Optional[dict] = None) -> Tuple[float, float, float, float]:
    """Robot x, y, yaw and top (mm above the sheet) a placement wants."""
    ox, oy, oyaw = bp.origin
    a = math.radians(oyaw)
    k = _kinds(kinds_cfg).get(p.kind, {})
    return (ox + math.cos(a) * p.u - math.sin(a) * p.v, oy + math.sin(a) * p.u + math.cos(a) * p.v,
            oyaw + p.yaw, p.base + float(k.get("H", 0.0)))


def _sym(kind: str, kinds_cfg=None) -> float:
    return float(_kinds(kinds_cfg).get(kind, {}).get("sym_deg", 180.0))


def _up(scene: Optional[Scene]) -> float:
    return float(((scene.health if scene else None) or {}).get("sheet_above_pr21", 0.0))


def _get(m, k, default=None):
    if m is None:
        return default
    if isinstance(m, dict):
        return m.get(k, default)
    return getattr(m, k, default)


def _entry(match_result, index: int):
    if match_result is None:
        return None
    if isinstance(match_result, dict):
        return match_result.get(index, match_result.get(str(index)))
    try:
        return match_result[index]
    except (IndexError, TypeError):
        return None


def _same(b: SeenBrick, kind: str, colour: Optional[str]) -> bool:
    return b.kind == kind and (colour is None or b.colour == colour)


def scene_ok(scene: Optional[Scene]) -> bool:
    if scene is None:
        return False
    h = scene.health or {}
    return h.get("ok", True) is not False and not h.get("no_pictures")


def nearest(scene: Scene, x: float, y: float, kind: Optional[str] = None, colour: Optional[str] = None,
            exclude: Iterable[str] = (), within: float = 1e9) -> Tuple[Optional[SeenBrick], float]:
    ex = set(exclude)
    best, bd = None, within
    for b in scene.bricks:
        if b.id in ex or (kind is not None and b.kind != kind) or (colour is not None and b.colour != colour):
            continue
        d = math.hypot(b.x - x, b.y - y)
        if d <= bd:
            best, bd = b, d
    return best, (bd if best is not None else float("inf"))


def _covered_by(p: Placement, bp: Blueprint, x: float, y: float, kinds_cfg=None) -> bool:
    """Would placement p's brick cover the point (x, y) (a built brick it now hides from the cameras)?"""
    from realarm.brickplan import _inside, rect
    tx, ty, tyaw, _ = target_pose(bp, p, kinds_cfg)
    k = _kinds(kinds_cfg).get(p.kind, {})
    return _inside((x, y), rect(tx, ty, tyaw, float(k.get("L", 0)), float(k.get("W", 0)), 2.0))


# ------------------------------------------------------------------ one step
def judge(placement: Placement, bp: Blueprint, scene_before: Optional[Scene], scene_after: Optional[Scene],
          match_result=None, picked_id: str = "", *, built: Optional[Dict[int, str]] = None, attempt: int = 1,
          want: Optional[Sequence[float]] = None, kinds_cfg=None, plan_path: str = "", secs: float = 0.0) -> StepResult:
    """The outcome of putting one brick down.  match_result: perception's scene.match(scene_after, bp, built)
    ({index: {"status", "err_xy", "err_yaw", "err_top", "dx", "dy", "seen"...}}); None = worked out here from
    the nearest brick of the right kind.  built: {placement index: brick id} already in the structure (checked
    for knocks).  want: (x, y, yaw, top) to judge against instead of the blueprint target (practice tasks that
    follow a brick that is a little off)."""
    kc = _kinds(kinds_cfg)
    base = dict(placement=placement.index, brick_id=picked_id, attempt=attempt, plan_path=plan_path, secs=secs)
    if not scene_ok(scene_after):
        return StepResult(outcome="not_seen", note="no usable picture after the step", **base)
    tx, ty, tyaw, ttop = want if want is not None else target_pose(bp, placement, kc)
    sym = _sym(placement.kind, kc)
    up_a, up_b = _up(scene_after), _up(scene_before)
    before = None
    if scene_before is not None:
        before = next((b for b in scene_before.bricks if b.id == picked_id), None)

    # 1. knocked: a built brick moved (compared with the look before the step)
    knocked = []
    if built and scene_before is not None:
        for i, _bid in built.items():
            if i == placement.index:
                continue
            p = next((q for q in bp.placements if q.index == i), None)
            if p is None:
                continue
            wx, wy, _, wtop = target_pose(bp, p, kc)
            # the built brick: right kind and colour AND at its own height (a new brick sitting on its studs
            # above it is not it), and never the brick just picked
            c0 = [b for b in scene_before.bricks if b.id != picked_id and b.kind == p.kind
                  and (p.colour is None or b.colour == p.colour) and abs((b.top - up_b) - wtop) <= TOP_MATCH
                  and math.hypot(b.x - wx, b.y - wy) <= 15.0]
            if not c0:
                continue                      # hidden before: can't tell
            b0 = min(c0, key=lambda b: math.hypot(b.x - wx, b.y - wy))
            c1 = [b for b in scene_after.bricks if b.id != picked_id and b.kind == p.kind
                  and (p.colour is None or b.colour == p.colour) and abs((b.top - up_a) - wtop) <= TOP_MATCH
                  and math.hypot(b.x - b0.x, b.y - b0.y) <= 60.0]
            if not c1:
                if not _covered_by(placement, bp, b0.x, b0.y, kc):
                    knocked.append((i, None))
                continue
            d1 = min(math.hypot(b.x - b0.x, b.y - b0.y) for b in c1)
            if d1 > KNOCK_MM:
                knocked.append((i, round(d1, 1)))

    # 2. the placed brick
    m = _entry(match_result, placement.index)
    seen = None
    if m is not None and _get(m, "status") == "present" and not _get(m, "inferred", False) \
            and _get(m, "err_xy") is not None:
        ex, ey = float(_get(m, "dx")), float(_get(m, "dy"))
        eyaw, etop = float(_get(m, "err_yaw") or 0.0), float(_get(m, "err_top") or 0.0)
        seen = (tx + ex, ty + ey)
        if want is not None:                  # re-base on the given target
            s = _get(m, "seen")
            if s:
                ex, ey = s[0] - tx, s[1] - ty
                eyaw, etop = wrap(s[2] - tyaw, sym), s[3] - ttop
                seen = (s[0], s[1])
    elif m is not None and _get(m, "status") == "wrong_kind" and _get(m, "seen") \
            and _get(m, "err_xy") is not None and float(_get(m, "err_xy")) <= 60.0:
        s = _get(m, "seen")
        b, _ = nearest(scene_after, s[0], s[1], placement.kind, placement.colour, within=2.0)
        if b is not None:                     # our brick, at the wrong height (slid off / tilted)
            ex, ey, eyaw, etop = s[0] - tx, s[1] - ty, wrap(s[2] - tyaw, sym), s[3] - ttop
            seen = (s[0], s[1])
        else:
            ex = ey = eyaw = etop = None
    else:
        ex = ey = eyaw = etop = None
        if m is None:                         # no match: the nearest brick of the right kind near the target
            excl = set((built or {}).values()) - {picked_id}
            b, d = nearest(scene_after, tx, ty, placement.kind, placement.colour, exclude=excl, within=60.0)
            if b is not None and abs((b.top - up_a) - ttop) <= 30.0:
                ex, ey = b.x - tx, b.y - ty
                eyaw, etop = wrap(b.yaw - tyaw, sym), (b.top - up_a) - ttop
                seen = (b.x, b.y)

    # not lifted: the picked brick is still exactly where it was (and that is not where it should be)
    def still_there():
        """The brick of the picked kind still where the picked one stood, at the same height."""
        c = [b for b in scene_after.bricks if b.kind == before.kind and b.colour == before.colour
             and math.hypot(b.x - before.x, b.y - before.y) <= STILL_MM
             and abs((b.top - up_a) - (before.top - up_b)) <= 10.0]
        if not c:
            return None, float("inf")
        b = min(c, key=lambda q: math.hypot(q.x - before.x, q.y - before.y))
        return b, math.hypot(b.x - before.x, b.y - before.y)

    moves_far = before is not None and math.hypot(before.x - tx, before.y - ty) > MOVE_MM
    if before is not None:
        still, ds = still_there()
        # only a brick meant to MOVE (more than 15 mm) can be called not lifted: a turn in place, a put-back, a
        # retry near the target or a re-seat push lands where it lay, which by position alone looks the same as
        # not lifting it; those are judged by where the brick is (placed / misplaced)
        if still is not None and moves_far and ds <= 3.0 and abs(wrap(still.yaw - before.yaw, sym)) <= 3.0:
            return StepResult(outcome="not_lifted", note="the brick is still where it was", **base)

    if ex is not None:
        exy = math.hypot(ex, ey)
        r = dict(err_xy=round(exy, 2), err_yaw=round(eyaw, 2), err_top=round(etop, 2), dx=round(ex, 2),
                 dy=round(ey, 2))
        if knocked:
            out, note = "knocked", "built brick(s) moved: " + ", ".join(
                f"placement {i} ({'gone' if d is None else f'{d} mm'})" for i, d in knocked)
        elif PLACED_TOP < etop <= SEAT_MAX and exy <= SEAT_XY:
            out, note = "not_seated", f"its top is {etop:.1f} mm too high: sitting on its studs"
        elif exy <= PLACED_XY and abs(eyaw) <= PLACED_YAW and abs(etop) <= PLACED_TOP:
            out, note = "placed", ""
        else:
            bits = []
            if exy > PLACED_XY:
                bits.append(f"{exy:.1f} mm off")
            if abs(eyaw) > PLACED_YAW:
                bits.append(f"turned {eyaw:+.1f} deg")
            if etop < -PLACED_TOP:
                bits.append(f"{-etop:.0f} mm too low")
            elif etop > PLACED_TOP:
                bits.append(f"{etop:.0f} mm too high")
            out, note = "misplaced", ", ".join(bits)
        return StepResult(outcome=out, note=note, **r, **base)

    if before is not None and moves_far:
        still, ds = still_there()
        if still is not None:
            return StepResult(outcome="not_lifted", note=f"a {before.kind} is still {ds:.0f} mm from where it was",
                              **base)
    if knocked:
        return StepResult(outcome="knocked", note="the brick is not at the target and built brick(s) moved", **base)
    return StepResult(outcome="dropped", note="the brick is neither at the target nor where it was", **base)


# ------------------------------------------------------------------ the whole structure
def structure_report(bp: Blueprint, scene: Scene, built: Optional[Dict[int, str]] = None, match_result=None,
                     kinds_cfg=None) -> dict:
    """Per placement: "placed" (within 5 mm / 3 deg / 3 mm), "off" (there but further off), "hidden" (under a
    placement that is there), "missing", "not_built" (not put down yet).  Overall: share placed, worst error,
    and a 0..100 score (share placed, less 2 points per mm of the worst error over 5 mm)."""
    kc = _kinds(kinds_cfg)
    built = built or {}
    if match_result is None:
        try:
            from .scene import match
            match_result = match(scene, bp, built, kinds_cfg)
        except Exception:                     # noqa: BLE001 -- perception not there yet: use the simple one below
            match_result = None
    rows, used = [], set()
    for p in sorted(bp.placements, key=lambda q: -q.base):
        tx, ty, tyaw, ttop = target_pose(bp, p, kc)
        m = _entry(match_result, p.index)
        st, e = "missing", {}
        if m is not None:
            if _get(m, "status") == "present" and _get(m, "inferred", False):
                st = "hidden"
            elif _get(m, "status") == "present":
                e = {"err_xy": _get(m, "err_xy"), "err_yaw": _get(m, "err_yaw"), "err_top": _get(m, "err_top")}
        else:
            b, d = nearest(scene, tx, ty, p.kind, p.colour, exclude=used, within=60.0)
            if b is not None and abs((b.top - _up(scene)) - ttop) <= 12.0:
                used.add(b.id)
                e = {"err_xy": round(d, 2), "err_yaw": round(wrap(b.yaw - tyaw, _sym(p.kind, kc)), 2),
                     "err_top": round(b.top - _up(scene) - ttop, 2)}
        if e:
            ok = e["err_xy"] <= PLACED_XY and abs(e["err_yaw"] or 0) <= PLACED_YAW and abs(e["err_top"] or 0) <= PLACED_TOP
            st = "placed" if ok else "off"
        if st == "missing" and p.index not in built:
            st = "not_built"
        rows.append({"index": p.index, "kind": p.kind, "colour": p.colour, "level": p.level, "status": st, **e})
    rows.sort(key=lambda r: r["index"])
    # The pole cameras can't see a brick under another one.  A lower placement that isn't seen counts as in place
    # ("hidden") when a placement standing on it (directly or higher up) is seen placed at the right height,
    # which is how scene.match reports "inferred" too.
    by = {r["index"]: r for r in rows}
    above: Dict[int, List[int]] = {}
    for p in bp.placements:
        for s_ in p.supports:
            above.setdefault(s_, []).append(p.index)

    def covered_ok(i, seen=()):
        for j in above.get(i, []):
            if j in seen:
                continue
            rj = by.get(j)
            if rj is None:
                continue
            if rj["status"] == "placed" or (rj["status"] == "hidden" and covered_ok(j, seen + (i,))):
                return True
            if covered_ok(j, seen + (i,)):
                return True
        return False
    for _ in range(len(rows)):
        changed = False
        for r in sorted(rows, key=lambda r: -next(q.base for q in bp.placements if q.index == r["index"])):
            if r["status"] in ("missing", "not_built") and covered_ok(r["index"]):
                r["status"], changed = "hidden", True
        if not changed:
            break
    n = len(rows)
    good = sum(1 for r in rows if r["status"] in ("placed", "hidden"))
    errs = [r["err_xy"] for r in rows if r.get("err_xy") is not None]
    worst = max(errs) if errs else None
    share = good / n if n else 0.0
    score = max(0.0, 100.0 * share - 2.0 * max(0.0, (worst or 0.0) - PLACED_XY))
    return {"placements": rows, "placed": good, "total": n, "share": round(share, 3),
            "max_err_mm": None if worst is None else round(worst, 2), "score": round(score, 1),
            "complete": good == n}


def session_metrics(results: Sequence[StepResult]) -> dict:
    """Counts per outcome, first-try success, mean and worst error of the bricks placed, time."""
    res = list(results)
    counts = {o: 0 for o in OUTCOMES}
    for r in res:
        counts[r.outcome] = counts.get(r.outcome, 0) + 1
    by_pl: Dict[int, List[StepResult]] = {}
    for r in res:
        by_pl.setdefault(r.placement, []).append(r)
    first = [v[0] for v in by_pl.values()]
    placed = [r for r in res if r.outcome == "placed"]
    errs = [r.err_xy for r in placed if r.err_xy is not None]
    return {"steps": len(res), "placements": len(by_pl), "outcomes": {k: v for k, v in counts.items() if v},
            "placed": len(placed), "step_success": round(len(placed) / len(res), 3) if res else None,
            "first_try": round(sum(1 for r in first if r.outcome == "placed") / len(first), 3) if first else None,
            "placements_done": sum(1 for v in by_pl.values() if any(r.outcome == "placed" for r in v)),
            "mean_err_mm": round(sum(errs) / len(errs), 2) if errs else None,
            "max_err_mm": round(max(errs), 2) if errs else None,
            "secs": round(sum(r.secs for r in res), 1),
            "robot_loop": {o: sum(1 for r in res if to_robot_loop(r) == o)
                           for o in ("placed", "not_seated", "not_lifted", "dropped", "move_failed")}}
