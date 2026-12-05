"""The build loop's doctor (core agent, 5 Dec): checks before a session, and after every step decides what to do
about what went wrong, in plain words.

before_session(eyes) -> dict {"ok", "problems", "warnings", "scene"}: refuses to start when the cameras can't
see the sheet markers, a camera has moved, the reprojection is bad, no brick is seen, or no brick is in reach.

after_step(result, history) -> Action.  The rules (first match wins):
  same placement failed 3 times, or 3 failures in a row     -> stop, and say why
  refused (planner / dry run said no)                       -> re-look once, then stop
  not_seen                                                  -> park and re-look, up to 2 times, then stop
  placed                                                    -> next (small leftover errors are still learnt)
  not_seated                                                -> re-seat push with the empty cup, then press 1 mm
                                                               harder at that kind@level from now on
  misplaced                                                 -> learn the offset (memory), pick it up again
  not_lifted                                                -> retry; the 2nd time press 1 mm harder at the pick
                                                               and try another grip; the 3rd: check the cup seal
  dropped                                                   -> slow the carry, find the brick again, retry
  knocked                                                   -> fresh look and repair: take the bricks above the
                                                               moved one off, then rebuild from there
  move_failed                                               -> stop (the robot or the run stopped)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

from .types import StepResult

FAIL = ("misplaced", "not_seated", "not_lifted", "dropped", "knocked", "refused", "move_failed", "not_seen")
MAX_SAME = 3
MAX_ROW = 3
MAX_RELOOK = 2


@dataclass
class Action:
    kind: str                   # next | retry | reseat | relook | repair | stop
    why: str                    # plain words for the log and the screen
    fix: Dict[str, object] = field(default_factory=dict)   # what the loop should change before the retry
    diagnosis: str = ""         # one plain-language sentence for the session log

    def as_dict(self):
        return {"kind": self.kind, "why": self.why, "fix": dict(self.fix), "diagnosis": self.diagnosis}


_ALIAS = {"tan": "khaki", "beige": "khaki", "gray": "grey"}


def _col(c) -> str:
    c = str(c or "").lower()
    return _ALIAS.get(c, c)


# ------------------------------------------------------------------ words
def direction(dx: float, dy: float, x: Optional[float] = None, y: Optional[float] = None) -> str:
    """Where an error points, in the words used everywhere in buildloop (goal.py, structures.directions):
    towards / away from the robot (radial from the robot base at 0, 0), or to the LEFT / RIGHT as Alastair sees it
    standing across the sheet facing the robot: left = robot +X, right = robot -X."""
    if x is None or y is None or math.hypot(x, y) < 1.0:
        ux, uy = 0.0, 1.0                 # the sheet is on the robot's +Y side
    else:
        r = math.hypot(x, y)
        ux, uy = x / r, y / r
    rad = dx * ux + dy * uy
    side = dx                              # robot +X = the operator's left
    if abs(rad) >= abs(side):
        return "away from the robot" if rad > 0 else "towards the robot"
    return "to the left (facing the robot)" if side > 0 else "to the right (facing the robot)"


def _fails(history: Sequence[StepResult]) -> List[StepResult]:
    return [h for h in history if h.outcome in FAIL]


# ------------------------------------------------------------------ before a session
def before_session(eyes=None, *, scene=None, limits: Optional[dict] = None, need: Optional[Dict[str, int]] = None,
                   min_markers: int = 4, max_reproj_px: float = 3.0, max_moved_deg: float = 3.0) -> dict:
    """Look once (or use `scene`) and check the cameras and the bricks.  need: {"yellow D2": 2, ...} from a
    blueprint (warns if fewer are seen).  Returns {"ok", "problems", "warnings", "scene", "summary"}."""
    probs, warns = [], []
    if scene is None:
        try:
            scene = eyes.look("doctor: before the session")
        except Exception as e:                 # noqa: BLE001 -- a camera error is a reason to refuse, in words
            return {"ok": False, "problems": [f"the cameras could not take a picture: {e}"], "warnings": [],
                    "scene": None, "summary": "no picture"}
    h = dict(scene.health or {})
    if h.get("ok") is False or h.get("no_pictures"):
        probs.append("the cameras gave no usable picture: " + str(h.get("reason") or h.get("why") or "check the USB "
                                                                                                    "cables"))
    mk = h.get("markers", h.get("markers_seen"))
    if isinstance(mk, dict):
        for cam, n in mk.items():
            if isinstance(n, (int, float)) and n < min_markers:
                probs.append(f"camera {cam} sees only {int(n)} sheet markers (needs {min_markers}): is something "
                             f"covering the sheet, or the camera knocked?")
    elif isinstance(mk, (int, float)) and mk < min_markers:
        probs.append(f"the cameras see only {int(mk)} sheet markers (need {min_markers})")
    rp = h.get("reproj_px", h.get("reprojection_px"))
    if isinstance(rp, dict):
        for cam, v in rp.items():
            if isinstance(v, (int, float)) and v > max_reproj_px:
                probs.append(f"camera {cam}'s fit to the sheet is off by {v:.1f} px (more than {max_reproj_px:.0f}): "
                             f"re-locate the cameras")
    elif isinstance(rp, (int, float)) and rp > max_reproj_px:
        probs.append(f"the cameras' fit to the sheet is off by {rp:.1f} px: re-locate the cameras")
    moved = h.get("camera_moved") or h.get("moved")
    if moved:
        probs.append(f"camera {moved if isinstance(moved, str) else ''} has moved since it was calibrated: "
                     f"re-run the camera check before building".replace("camera  has", "a camera has"))
    for cam, deg in (h.get("moved_deg") or {}).items():      # scene.PoleEyes: degrees since 'locate'
        if isinstance(deg, (int, float)) and deg > max_moved_deg:
            probs.append(f"camera {cam} has turned {deg:.1f} deg since it was located: tighten it and run "
                         f"'python -m realcam locate' again")
        elif isinstance(deg, (int, float)) and deg > 0.5:
            warns.append(f"camera {cam} has moved {deg:.1f} deg since it was located (its live pose is used)")
    for w in scene.warnings or ():
        warns.append(str(w))
    bricks = list(scene.bricks)
    if not bricks:
        probs.append("no bricks seen on the sheet")
    if limits is None:
        try:
            from realarm import config as C
            limits = C.touch_limits(C.load())
        except Exception:                      # noqa: BLE001
            limits = None
    if limits and bricks:
        bx, by = limits["box"]["x"], limits["box"]["y"]
        out = [b for b in bricks if not (bx[0] + 30 <= b.x <= bx[1] - 30 and by[0] + 30 <= b.y <= by[1] - 30)]
        for b in out:
            warns.append(f"{b.colour} {b.kind} at ({b.x:.0f}, {b.y:.0f}) is outside the arm's box: it won't be used")
        if len(out) == len(bricks):
            probs.append("every brick seen is outside the arm's box (TOUCH2 X/Y limits)")
    low = [b for b in bricks if b.conf < 0.6]
    if low:
        warns.append(f"{len(low)} brick(s) seen with low confidence (under 0.6): " + ", ".join(b.id for b in low[:4]))
    dis = [b for b in bricks if b.disagree_mm > 8.0]
    if dis:
        warns.append("cameras A and B disagree by more than 8 mm on " + ", ".join(b.id for b in dis[:4]))
    have: Dict[str, int] = {}
    for b in bricks:
        have[f"{b.colour} {b.kind}"] = have.get(f"{b.colour} {b.kind}", 0) + 1
    for k, n in (need or {}).items():
        parts = str(k).split()
        kind = parts[-1]
        col = _col(parts[0]) if len(parts) > 1 and parts[0] not in ("any", "None") else None
        got = sum(1 for b in bricks if b.kind == kind and (col is None or _col(b.colour) == col))
        if got < n:
            probs.append(f"the build needs {n} {k} but the cameras see {got}")
    summary = ", ".join(f"{n} {k}" for k, n in sorted(have.items())) or "nothing"
    return {"ok": not probs, "problems": probs, "warnings": warns, "scene": scene, "summary": summary,
            "colours": sorted({b.colour for b in bricks})}


# ------------------------------------------------------------------ after each step
def after_step(result: StepResult, history: Sequence[StepResult], *, where: Optional[Sequence[float]] = None,
               relooks: int = 0, reseats: int = 0, max_same: int = MAX_SAME, max_row: int = MAX_ROW,
               row_history: Optional[Sequence[StepResult]] = None) -> Action:
    """What to do next.  history: the earlier results of this session (not including `result`).  where: the
    target's robot x, y (for words like "towards the robot").  relooks / reseats: how many times this step has
    already been re-looked / re-seated."""
    o, i = result.outcome, result.placement
    name = f"Placement {i}"
    same = [h for h in history if h.placement == i] + [result]
    same_fail = [h for h in same if h.outcome in FAIL]
    row = 0                                  # failures in a row: across the whole session when row_history is given
    for h in list(row_history if row_history is not None else history) + [result]:
        row = row + 1 if h.outcome in FAIL else 0

    if o == "placed":
        extra = ""
        if result.err_xy is not None and result.err_xy > 1.5 and where is not None:
            extra = f" ({result.err_xy:.1f} mm {direction(result.dx or 0, result.dy or 0, *where[:2])})"
        return Action("next", f"{name} placed{extra}.", {"learn": True})

    # stop rules
    if len(same_fail) >= max_same:
        kinds = ", ".join(sorted({h.outcome.replace('_', ' ') for h in same_fail}))
        return Action("stop", f"{name} failed {len(same_fail)} times ({kinds}). Stopping so you can look at it.",
                      diagnosis=f"{name} failed {len(same_fail)} times in a row ({kinds}): stopped.")
    if row >= max_row:
        return Action("stop", f"{row} steps in a row went wrong. Stopping so you can check the cell.",
                      diagnosis=f"{row} failures in a row: stopped.")

    if o == "move_failed":
        return Action("stop", f"The run stopped during placement {i}: {result.note or 'see the real run log'}.",
                      diagnosis=f"{name}: the arm's run stopped ({result.note}).")
    if o == "refused":
        if relooks < 1:
            return Action("relook", f"The planner or the dry run said no ({result.note}). Looking again once.",
                          {"park": True}, diagnosis=f"{name} was refused: {result.note}. Re-looking once.")
        return Action("stop", f"{name} can't be planned safely: {result.note}",
                      diagnosis=f"{name} refused twice: {result.note}")
    if o == "not_seen":
        if relooks < MAX_RELOOK:
            return Action("relook", "The cameras didn't give a clear picture. Parking and looking again.",
                          {"park": True}, diagnosis=f"{name}: not seen after the step; re-look {relooks + 1}.")
        return Action("stop", "The cameras still can't see the result after 2 more looks. Check the cameras and "
                              "the light.", diagnosis=f"{name}: not seen after {relooks + 1} looks: stopped.")

    if o == "not_seated":
        if reseats < 1:
            return Action("reseat", f"{name} is sitting on its studs ({result.err_top:+.1f} mm). Pressing it down "
                                    f"with the empty cup, and pressing 1 mm harder at this level from now on.",
                          {"press_place": 1.0, "learn": True},
                          diagnosis=f"{name} sat {result.err_top:.1f} mm high on its studs: re-seat push, place press "
                                    f"+1 mm.")
        return Action("retry", f"{name} is still on its studs after a push. Picking it up and placing it again.",
                      {"press_place": 1.0, "learn": True},
                      diagnosis=f"{name} still not seated after a push: re-placing it.")

    if o == "misplaced":
        d = ""
        if where is not None and result.dx is not None:
            d = " " + direction(result.dx, result.dy, *where[:2])
        prev = [h for h in same[:-1] if h.outcome == "misplaced" and h.dx is not None]
        consistent = False
        if prev and result.dx is not None:
            p = prev[-1]
            consistent = (p.dx * result.dx + p.dy * result.dy) > 0
        times = f"{len(prev) + 1} times" if consistent else "once"
        step = min(3.0, 0.5 * (result.err_xy or 0.0))
        return Action("retry", f"{name} landed {result.err_xy:.1f} mm off{d}. Correcting the aim and placing it "
                               f"again.", {"learn": True},
                      diagnosis=f"{name} landed {result.err_xy:.0f} mm{d} {times}: corrected the place target by "
                                f"{step:.0f} mm.")

    if o == "not_lifted":
        n = sum(1 for h in same if h.outcome == "not_lifted")
        if n >= 2:
            return Action("retry", f"{name}: the cup didn't lift the brick {n} times. Pressing 1 mm harder at the "
                                   f"pick and trying another grip. If it fails again, check the cup's seal and the "
                                   f"air.", {"press_pick": 1.0, "alt_grip": True, "check_seal": True},
                          diagnosis=f"{name}: not lifted {n} times: pick press +1 mm, other grip; check the seal.")
        return Action("retry", f"{name}: the cup didn't lift the brick. Trying again.", {},
                      diagnosis=f"{name}: not lifted once: retry.")

    if o == "dropped":
        return Action("retry", f"{name}: the brick fell off the cup on the way. Finding it again and carrying it "
                               f"slower.", {"slow": True, "park": True},
                      diagnosis=f"{name}: dropped in the carry: slower carry, re-find.")

    if o == "knocked":
        return Action("repair", f"Placement {i} knocked part of the build ({result.note}). Taking a fresh look and "
                                f"rebuilding from the brick that moved.", {"park": True},
                      diagnosis=f"{name} knocked the structure ({result.note}): repair from a fresh look.")

    return Action("stop", f"Unknown outcome {o!r}.", diagnosis=f"{name}: unknown outcome {o}.")
