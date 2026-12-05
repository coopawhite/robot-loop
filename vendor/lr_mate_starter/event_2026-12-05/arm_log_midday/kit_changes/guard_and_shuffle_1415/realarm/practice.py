"""Practice loop: the real arm picks a cube the cameras see and puts it somewhere new on the sheet, looks again,
scores itself, and writes every attempt for the team (teamloop bundles).  Optionally a camera servo corrects the
cup over each target (servo_hook_factory) and refines the calibration as it goes.

    python -m realarm practice --real --deadman-start --attempts 20     (T1: Alastair holds the deadman)
    python -m realarm practice --real --mode auto --attempts 50         (AUTO: typed checklist + status page)

Same gates as core.real_run, in the same order: no AI agent / a human terminal, TOUCH profile, TOUCH2 with
suction on the robot, STOP file, injection guard, live pre-check (PR[21], R[10], TOUCH2 listing, first move),
then the approval (T1 deadman start or the typed phrase; AUTO: its typed checklist and the status page), then a
MotionLock.  Plans are made at run time, so there is no proof file: instead EVERY attempt's plan is
  1. validated from the arm's live position (reach, wrist, collisions, TOUCH limits), as AUTO does, and
  2. run first on an in-process pretend controller (the dry run), and only then on the real link.
Every move still goes through run_prims (pre-check from the live position, 2 mm readback stop, STOP file).

Stops: 3 failed attempts in a row, a readback / refusal / robot error, STOP, Ctrl+C, no cube to pick, the status
page (AUTO).  The arm is left where it stopped (a hard stop never moves it again).

Data, under runs/practice/<session>/:
  raw/<attempt_id>/<written_at>/...   teamloop bundles (attempt.json, frames.jsonl, before/after.png, review.json)
  extras/<attempt_id>.json            our extras: finds before/after, plan, servo looks, run result
  summary.csv                         one row per attempt
  session.json                        settings and totals
tools/export_practice.py zips a session for the teammates.
"""
from __future__ import annotations

import csv
import inspect
import json
import math
import os
import random
import time
from typing import Callable, Dict, List, Optional

from . import config as C
from . import gates as G
from .runlog import RunLog, read as read_log
from .validate import validate

PRACTICE_ROOT = os.path.join(C.ROOT, "runs", "practice")
SUMMARY_FIELDS = ["attempt", "attempt_id", "started_at", "kind", "seen_x", "seen_y", "seen_conf", "target_x",
                  "target_y", "landed_x", "landed_y", "place_err_mm", "placed", "cause", "cause_detail",
                  "run_ok", "run_reason", "moves", "duration_s", "servo_looks", "servo_first_err_mm",
                  "servo_total_mm", "worst_readback_mm"]


class PracticeStop(Exception):
    pass


# ------------------------------------------------------------------ choosing what to do
def pickable(res: dict, limits: dict, min_conf: float = 0.6) -> List[dict]:
    """Cubes from a find result that the arm may pick: robot coordinates, confident, inside TOUCH's box."""
    bx, by = limits["box"]["x"], limits["box"]["y"]
    out = []
    for b in res.get("cubes", []):
        if "x" not in b or b.get("confidence", 0.0) < min_conf:
            continue
        if not b.get("in_touch_box", True):
            continue
        if not (bx[0] <= b["x"] <= bx[1] and by[0] <= b["y"] <= by[1]):
            continue
        out.append(b)
    return out


def choose_cube(cubes: List[dict], rng: random.Random, history: List[dict]) -> dict:
    """Rotate through the colours (least recently moved first), then the most confident of that colour."""
    last = {}
    for k, h in enumerate(history):
        last[h.get("kind")] = k
    kinds = sorted({b["kind"] for b in cubes}, key=lambda c: (last.get(c, -1), rng.random()))
    pool = [b for b in cubes if b["kind"] == kinds[0]]
    return max(pool, key=lambda b: b.get("confidence", 0.0))


def choose_spot(s2r, cubes: List[dict], limits: dict, rng: random.Random, size_mm: float = 60.0,
                min_gap_mm: float = 90.0, tries: int = 400, sheet_w: float = 420.0, sheet_h: float = 297.0,
                avoid: Optional[List[List[float]]] = None) -> Optional[List[float]]:
    """A random free spot on the sheet (robot X, Y): the whole cube on the sheet with 15 mm to spare, at least
    min_gap_mm from every cube (including the one being moved) and from `avoid`, inside TOUCH's box with 10 mm
    to spare.  None if nothing fits."""
    bx, by = limits["box"]["x"], limits["box"]["y"]
    m = size_mm / 2.0 + 15.0
    others = [(b["x"], b["y"]) for b in cubes if "x" in b] + [tuple(a[:2]) for a in (avoid or [])]
    for _ in range(tries):
        sx, sy = rng.uniform(m, sheet_w - m), rng.uniform(m, sheet_h - m)
        X, Y = s2r.to_robot(sx, sy)
        if not (bx[0] + 10 <= X <= bx[1] - 10 and by[0] + 10 <= Y <= by[1] - 10):
            continue
        if all(math.hypot(X - ox, Y - oy) >= min_gap_mm for ox, oy in others):
            return [round(X, 1), round(Y, 1), round(sx, 1), round(sy, 1)]
    return None


def attempt_plan(cube: dict, spot: List[float], k: int, *, dz: float, press: float, hover: float,
                 speed: float) -> dict:
    """pick the cube and put it down at spot (cup-tip frame, like `realcam plan --pick`)."""
    top = float(cube["top_z"]) - dz - press
    part = f"{cube['kind']}_cube"
    return {"name": f"practice {k:03d} {cube['kind']}", "source": "practice",
            "frame": "LR Mate world frame, mm, cup tip",
            "steps": [
                {"op": "check", "note": "start: vacuum off", "expect": {"holding": False}},
                {"op": "pick", "xyz_mm": [cube["x"], cube["y"], round(top, 1)], "yaw_deg": 0.0, "speed_pct": speed,
                 "approach_mm": hover, "part": part, "note": f"pick the {cube['kind']} cube",
                 "sheet_xy": [cube.get("sheet_x"), cube.get("sheet_y")]},
                {"op": "place", "xyz_mm": [spot[0], spot[1], round(top + 1.0, 1)], "yaw_deg": 0.0,
                 "speed_pct": speed, "approach_mm": hover, "part": part, "note": "put it down at the new spot",
                 "sheet_xy": [spot[2], spot[3]] if len(spot) > 3 else None}]}


def _strip(plan: dict) -> dict:
    """The plan without our extra keys (the plan schema warns on unknown keys)."""
    return {**plan, "steps": [{k: v for k, v in s.items() if k != "sheet_xy"} for s in plan["steps"]]}


def score(cube: dict, spot: List[float], after: dict, run: dict, tol_mm: float = 15.0) -> dict:
    """Where did the cube end up?  placed: a cube of its colour within tol_mm of the spot."""
    same = [b for b in after.get("cubes", []) if b.get("kind") == cube["kind"] and "x" in b]
    near_spot = min(same, key=lambda b: math.hypot(b["x"] - spot[0], b["y"] - spot[1]), default=None)
    d_spot = None if near_spot is None else math.hypot(near_spot["x"] - spot[0], near_spot["y"] - spot[1])
    at_start = any(math.hypot(b["x"] - cube["x"], b["y"] - cube["y"]) <= tol_mm for b in same)
    placed = d_spot is not None and d_spot <= tol_mm and bool(run.get("ok"))
    cause, detail = None, None
    if not placed:
        reason = str(run.get("reason", ""))
        if not run.get("ok"):
            low = reason.lower()
            if "stop" in low or "ctrl+c" in low or "operator" in low or "status page" in low:
                cause = "operator_stop"
            elif "refused" in low or "pre-check" in low or "validation" in low:
                cause = "move_rejected"
            elif "reach" in low or "motn" in low:
                cause = "out_of_reach"
            else:
                cause = "unknown"
            detail = reason
        elif d_spot is not None and d_spot <= 3 * tol_mm:
            cause, detail = "place_offset", f"landed {d_spot:.1f} mm from the spot"
        elif at_start:
            cause, detail = "seal_fail", "the cube is still where it was (no seal, or the cup missed it)"
        elif not same:
            cause, detail = "vision_miss", f"no {cube['kind']} cube seen after the attempt"
        else:
            cause, detail = "drop_in_carry", (f"nearest {cube['kind']} cube {d_spot:.0f} mm from the spot"
                                              if d_spot is not None else "cube not at the start or the spot")
    landed = None if near_spot is None else [round(near_spot["x"], 1), round(near_spot["y"], 1)]
    return {"placed": bool(placed), "place_err_mm": None if d_spot is None else round(d_spot, 2),
            "landed": landed, "still_at_start": at_start, "cause": cause, "detail": detail}


# ------------------------------------------------------------------ data
PHASES = (("pick: hover", "approach"), ("pick: descend", "grip"), ("pick: rise", "lift"),
          ("place: hover", "carry"), ("place: descend", "release"), ("place: rise", "retreat"))


def _phase(label: str) -> str:
    for key, ph in PHASES:
        if label.startswith(key):
            return ph
    return "look" if label.startswith("check") else "carry"


def frames_from_log(events: List[dict], pr21_z: float, attempt_id: str, episode_index: int, reward: float) -> List[dict]:
    """robot.frames rows (one per move) from an attempt's run log: state = where the cup was before the move,
    action = [x, y, height above PR[21], cup code, wrist angle] sent."""
    labels = {e["step"]: e.get("label", "") for e in events if e["kind"] == "send"}
    rbs = [e for e in events if e["kind"] == "readback"]
    t0 = rbs[0]["t"] if rbs else 0.0
    rows, prev, cup = [], None, 0
    for j, e in enumerate(rbs):
        tgt, rb = e.get("target") or [0, 0, 0], e.get("readback") or e.get("target") or [0, 0, 0]
        code = int(e.get("R14", cup) or 0)
        act = [round(tgt[0], 2), round(tgt[1], 2), round(tgt[2] - pr21_z, 2), code, round(float(e.get("R15", 0.0) or 0.0), 2)]
        state = prev or [act[0], act[1], act[2], 0, act[4]]
        rows.append({"attempt_id": attempt_id, "episode_index": episode_index, "frame_index": j,
                     "timestamp": round(e["t"] - t0, 3), "task_index": 0, "task": "pick the block and place it on the pad",
                     "state": state, "action": act, "image": None, "reward": reward if j == len(rbs) - 1 else 0.0,
                     "done": j == len(rbs) - 1, "ok": e.get("err_mm", 0.0) <= 2.0, "r10": 2, "alarm": None,
                     "code": None, "phase": _phase(labels.get(e.get("step"), ""))})
        cup = 1 if code == 1 else 0
        prev = [round(rb[0], 2), round(rb[1], 2), round(rb[2] - pr21_z, 2), cup, act[4]]
    return rows


def png_of(frame, width: int = 480) -> Optional[bytes]:
    if frame is None:
        return None
    try:
        import cv2
        h, w = frame.shape[:2]
        small = cv2.resize(frame, (width, int(round(h * width / float(w)))))
        ok, buf = cv2.imencode(".png", small)
        return bytes(buf) if ok else None
    except Exception:
        return None


def _frame_a(eyes):
    last = getattr(eyes, "last", None)
    if not last:
        return None
    frames = last[0] or {}
    return frames.get("A", next(iter(frames.values()), None)) if isinstance(frames, dict) else None


def _slim(res: dict) -> dict:
    keep = ("kind", "size_mm", "x", "y", "top_z", "height", "angle", "sheet_x", "sheet_y", "confidence",
            "n_cams", "disagree_mm", "flags", "in_touch_box")
    return {"cubes": [{k: b.get(k) for k in keep if k in b} for b in res.get("cubes", [])],
            "warnings": res.get("warnings", []), "t": res.get("t")}


# ------------------------------------------------------------------ the camera servo (optional)
class ServoHook:
    """realcam.servo.HoverServo for one attempt, logging its looks to the session's servo_looks.jsonl so the
    attempt's looks can go in the extras, and refine() can use this session's pole looks."""

    def __init__(self, plan: dict, s2r, log_file: str, grabber=None):
        from realcam import servo as SV
        self._SV = SV
        self.log_file = log_file
        self._n0 = len(SV.read_jsonl(log_file)) if os.path.isfile(log_file) else 0
        self.servo = SV.hook_from_plan(plan["steps"], s2r=s2r, log_file=log_file, grabber=grabber)

    def on_hover(self, row, link, it=0, pose=None, arrived=None):
        return self.servo.on_hover(row, link, it, pose, arrived=arrived)

    def close(self):
        self.servo.close()

    @property
    def looks(self) -> List[dict]:
        recs = self._SV.read_jsonl(self.log_file) if os.path.isfile(self.log_file) else []
        return recs[self._n0:]

    def refine(self) -> dict:
        return self._SV.refine(log_file=self.log_file)


def default_servo_factory(eyes, folder: Optional[str] = None):
    """servo_hook_factory for the real cameras: the servo reuses the eyes' A / B cameras (a camera cannot be
    opened twice) and opens the wrist camera once.  Pictures are taken after `after` (arrival + settle, from
    HoverServo), never from the driver queue (5 Dec: those still showed the arm before the move)."""
    state = {"wrist": None, "tried": False}

    def grab(after=None):
        if hasattr(eyes, "fresh_frames"):
            frames = dict(eyes.fresh_frames(after))
        else:
            frames = dict(eyes._frames()) if hasattr(eyes, "_frames") else {}
        if "wrist" not in frames:
            if not state["tried"]:
                state["tried"] = True
                try:
                    from realcam.cameras import FreshCams, cams_cfg, open_role
                    cc = cams_cfg()
                    if "wrist" in cc:
                        state["wrist"] = FreshCams({"wrist": open_role("wrist", cc)[0]})
                except (Exception, SystemExit):
                    state["wrist"] = None
            if state["wrist"] is not None:
                frames.update(state["wrist"].fresh_frames(after)[0])
        return frames

    def factory(*, plan, find, s2r, cfg, log, eyes=None):
        d = folder or os.path.dirname(log.folder)           # the session folder (log is the attempt's RunLog)
        return ServoHook(plan, s2r, os.path.join(d, "servo_looks.jsonl"), grabber=grab)

    def close():
        if state["wrist"] is not None:
            try:
                state["wrist"].close()
            except Exception:
                pass
    factory.close = close
    return factory


def _reload_s2r(eyes):
    from realcam import paths as rpaths
    from realcam.calib import Sheet2Robot
    d = rpaths.load("sheet2robot.json")
    if d is None:
        return None
    new = Sheet2Robot(d)
    if hasattr(eyes, "s2r"):
        eyes.s2r = new
    return new


# ------------------------------------------------------------------ the loop
def _accepts(fn, name: str) -> bool:
    try:
        return name in inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False


def _practice_guard(cfg, guard, mode, eyes, out, log):
    """The collision guard for practice (--guard, collide.enabled, ON in AUTO).  It reuses the eyes' pole cameras
    (a camera cannot be opened twice); no wrist camera here.  GuardError -> GateRefused before approval."""
    from collide.guard import GuardError, guard_wanted, load_cfg, make_guard, settings_block
    if not guard_wanted(cfg, guard, mode):
        return None
    gc = load_cfg(settings_block(cfg))
    cams = getattr(eyes, "cams", None)
    want = bool(gc.get("auto_cameras" if mode == "auto" else "cameras", True))
    try:
        gd = make_guard(cfg, mode=mode, out=out, gcfg=gc, cameras=want and cams is not None, cams=cams)
    except GuardError as e:
        raise G.GateRefused("guard", str(e))
    if want and cams is None:
        out("collision guard: the eyes have no open cameras: static model only")
    log.event("collide_guard_on", mode=mode, cameras=gd.cams is not None, watch=gd.watch is not None)
    return gd


def practice_run(host: str, *, attempts: int, mode: str = "t1", deadman_start: bool = False,
                 servo_hook_factory: Optional[Callable] = None, eyes=None, cfg=None, out=print,
                 read: Callable[[str], str] = input, env=None, isatty=None, robot_factory=None, vacuum: str = "none",
                 seed: Optional[int] = None, press_mm: float = 15.0, hover_mm: float = 50.0, speed_pct: float = 50.0,
                 min_conf: float = 0.6, place_tol_mm: float = 15.0, max_fail_streak: int = 3,
                 auto_opts: Optional[dict] = None, s2r=None, session_root: Optional[str] = None,
                 refine_every: int = 5, guard: Optional[bool] = None) -> dict:
    """See the module docstring.  env / isatty / read / robot_factory are test hooks: when any is replaced the link
    must be the pretend controller on 127.0.0.1 (as in core.real_run)."""
    injected = env is not None or isatty is not None or read is not input or robot_factory is not None
    G.require_human(env, isatty)                                              # 1, 2
    cfg = cfg or C.load()
    if cfg["hackathon"]["profile"] != "touch":
        raise G.GateRefused("profile", "real runs use the TOUCH profile only (realarm/settings.json profile)")
    from .config import touch_limits
    tl = touch_limits(cfg)
    if not (tl["v2"] and tl["robot_has_vacuum"]):
        raise G.GateRefused("touch_v2", "practice needs TOUCH2 (R[14] suction) on the robot: touch_v2 in "
                                        "realarm/settings.json and has_vacuum in config/hackathon_cell.json")
    if mode not in ("t1", "auto"):
        raise G.GateRefused("mode", "mode is t1 or auto")
    if deadman_start and mode != "t1":
        raise G.GateRefused("deadman_start", "--deadman-start is for T1 only; AUTO keeps its typed checklist")
    if attempts < 1:
        raise G.GateRefused("attempts", "attempts must be at least 1")
    G.require_no_stop()                                                       # 6
    if eyes is None:
        from realcam.eyes import RealEyes
        eyes = RealEyes(roles=("A", "B"))
    if s2r is None:
        s2r = getattr(eyes, "s2r", None)
        if s2r is None:
            from realcam import paths as rpaths
            from realcam.calib import Sheet2Robot
            d = rpaths.load("sheet2robot.json")
            if d is None:
                raise G.GateRefused("sheet2robot", "no realcam/sheet2robot.json: python -m realcam sheet2robot")
            s2r = Sheet2Robot(d)
    rng = random.Random(seed)
    dz = float(tl.get("real_z_offset", 0.0))
    session = time.strftime("%Y%m%d_%H%M%S")
    folder = os.path.join(session_root or PRACTICE_ROOT, session)
    n = 1
    while os.path.exists(folder):
        n += 1
        folder = os.path.join(session_root or PRACTICE_ROOT, f"{session}_{n}")
    os.makedirs(os.path.join(folder, "extras"))
    session = os.path.basename(folder)
    log = RunLog(folder)
    log.event("start", mode=mode, host=host, attempts=attempts, deadman_start=deadman_start, seed=seed,
              press_mm=press_mm, hover_mm=hover_mm, cfg_hash=C.cfg_hash(cfg), servo=servo_hook_factory is not None)

    from lab.robots import WebRegisterRobot
    from teamloop.bundle import BundleWriter
    from .pretend import PretendController
    from .runner import run_prims
    from .touch import TouchLink
    h, _, p = host.partition(":")
    robot = robot_factory() if robot_factory else WebRegisterRobot(h, int(p or 80))
    if injected and not G.is_loopback(getattr(robot, "base", "")):
        log.event("refused", gate="injection", base=getattr(robot, "base", "?"))
        log.close({"ok": False, "refused": "injection"})
        raise G.GateRefused("injection", "test hooks (env / isatty / read / robot_factory) only work with the pretend "
                                         "controller on 127.0.0.1, never with the real arm")
    link = TouchLink(robot, cfg, real=True)
    writer = BundleWriter(folder)
    summary_path = os.path.join(folder, "summary.csv")
    with open(summary_path, "w", newline="") as f:
        csv.DictWriter(f, fieldnames=SUMMARY_FIELDS).writeheader()
    rows_out: List[dict] = []
    history: List[dict] = []

    def plan_next(k: int, live_pose):
        """look -> choose -> plan -> validate from the live pose.  Returns (res, cube, spot, plan, rep) or raises."""
        res = eyes.look_full()
        cubes = pickable(res, tl, min_conf)
        if not cubes:
            raise PracticeStop(f"no confident cube inside TOUCH's box to pick ({len(res.get('cubes', []))} seen)")
        tried = []
        for _ in range(6):
            cube = choose_cube(cubes, rng, history)
            spot = choose_spot(s2r, res.get("cubes", []), tl, rng, size_mm=float(cube.get("size_mm", 60.0)),
                               avoid=tried)
            if spot is None:
                raise PracticeStop("no free spot on the sheet at least 90 mm from every cube")
            plan = attempt_plan(cube, spot, k, dz=dz, press=press_mm, hover=hover_mm, speed=speed_pct)
            rep = validate(_strip(plan), cfg, profile="touch", start_pose=live_pose)
            if rep["ok"]:
                return res, cube, spot, plan, rep
            log.event("plan_refused", attempt=k, colour=cube["kind"], spot=spot, problems=rep["problems"][:4])
            tried.append(spot)
        raise PracticeStop(f"attempt {k}: six spots in a row failed validation ({rep['problems'][0]})")

    page, monitor, gd = None, None, None
    pc = PretendController(cfg)
    result = {"ok": True, "reason": f"all {attempts} attempts done"}
    try:
        pc.__enter__()
        dry_link = TouchLink(pc.link(), cfg)
        try:
            live = link.pose()
        except Exception as e:
            raise G.GateRefused("live", f"cannot read the arm's position ({e}): network 192.168.1.x? controller on?")
        first = plan_next(1, live)
        lv = G.live_precheck(link, first[4], cfg)                               # 7
        log.event("live_precheck", **lv)
        gd = _practice_guard(cfg, guard, mode, eyes, out, log)                  # 7b collision guard
        out(f"\nPRACTICE: {attempts} attempt(s): look, pick a cube, put it at a free spot, look again, score.")
        out(f"Live: arm at {[round(v, 1) for v in lv['pose'][:3]]}, R[10] = {lv['R10']}, PR[21] = {lv['PR21']}; "
            f"first cube {first[1]['kind']} at ({first[1]['x']:.0f}, {first[1]['y']:.0f}) -> "
            f"({first[2][0]:.0f}, {first[2][1]:.0f}).")
        if mode == "auto":
            from .auto import StatusPage, checklist
            ans = checklist(read, out, float((auto_opts or {}).get("override_cap", 30.0)))
            log.event("auto_checklist", **ans)
        if deadman_start:                                                     # 8
            G.deadman_start(out)
            log.event("approved", phrase=None, by="T1 deadman start (Alastair started the practice file)",
                      attempts=attempts)
        else:
            G.ask_phrase(read)
            log.event("approved", phrase=G.PHRASE, by="typed at the laptop", attempts=attempts)
        if mode == "auto":
            page = StatusPage(int((auto_opts or {}).get("status_port", 8810)),
                              float((auto_opts or {}).get("heartbeat_s", 3.0)))
            out(f"\nAUTO: open http://127.0.0.1:{page.port} (big status, any key = STOP) now.")
            t0 = time.monotonic()
            while page.last_beat is None and time.monotonic() - t0 < float((auto_opts or {}).get("page_wait_s", 60.0)):
                time.sleep(0.1)
            monitor = page.why_stop
        streak = 0
        pending = first
        with G.MotionLock():
            for k in range(1, attempts + 1):
                from .runner import stop_requested
                if stop_requested():
                    result = {"ok": False, "reason": "STOP file"}
                    break
                if page is not None:
                    page.state.update(status="RUNNING", attempt=k, of=attempts)
                t_start = time.monotonic()
                started = time.strftime("%Y-%m-%dT%H:%M:%S")
                try:
                    res, cube, spot, plan, rep = pending if pending is not None else plan_next(k, link.pose())
                except PracticeStop as e:
                    result = {"ok": False, "reason": str(e)}
                    log.event("practice_stop", attempt=k, reason=str(e))
                    break
                pending = None
                before_png = png_of(_frame_a(eyes))
                attempt_id = f"{session}_{k:03d}"
                alog = RunLog(os.path.join(folder, f"attempt_{k:03d}"))
                alog.event("attempt_start", attempt=k, colour=cube["kind"], seen=[cube["x"], cube["y"], cube.get("top_z")],
                           spot=spot, plan=plan)
                # the dry run of THIS plan on the in-process pretend controller, then the real link
                dres = run_prims(rep["prims"], dry_link, cfg, alog, profile="touch", vacuum="none", wait_scale=0.0)
                alog.event("dry_run", ok=dres["ok"], reason=dres["reason"])
                if not dres["ok"]:
                    alog.close()
                    result = {"ok": False, "reason": f"attempt {k}: dry run on the pretend controller failed: "
                                                      f"{dres['reason']}"}
                    log.event("practice_stop", attempt=k, reason=result["reason"])
                    break
                hook = None
                kw = {"profile": "touch", "vacuum": vacuum, "ask": read, "monitor": monitor}
                if gd is not None:
                    kw["guard"] = gd
                if servo_hook_factory is not None:
                    hook = servo_hook_factory(plan=plan, find=res, s2r=s2r, cfg=cfg, log=alog, eyes=eyes)
                    if hook is not None and _accepts(run_prims, "on_hover"):
                        kw["on_hover"] = getattr(hook, "on_hover", hook)
                    elif hook is not None:
                        alog.event("servo_unavailable", note="run_prims has no on_hover yet: running without correction")
                try:
                    run = run_prims(rep["prims"], link, cfg, alog, **kw)
                finally:
                    alog.close()
                try:
                    after = eyes.look_full()
                except Exception as e:                       # noqa: BLE001 -- a failed look is a vision miss
                    after = {"cubes": [], "warnings": [f"look failed: {e}"]}
                after_png = png_of(_frame_a(eyes))
                sc = score(cube, spot, after, run, place_tol_mm)
                looks = list(getattr(hook, "looks", []) or []) if hook is not None else []
                servo_first = next((l.get("err_mm") for l in looks if l.get("err_mm") is not None), None)
                servo_total = round(sum(float(l.get("err_mm") or 0.0) for l in looks if l.get("corr_robot_xy")), 2) \
                    if looks else None
                events = read_log(os.path.join(alog.folder, "log.jsonl"))
                real_events = events[[i for i, e in enumerate(events) if e["kind"] == "dry_run"][-1] + 1:] \
                    if any(e["kind"] == "dry_run" for e in events) else events
                frames = frames_from_log(real_events, tl["pr21_z"], attempt_id, k - 1, 1.0 if sc["placed"] else 0.0)
                dur = round(time.monotonic() - t_start, 2)
                row = {"attempt_id": attempt_id, "run_id": session, "episode_index": k - 1, "source": "real",
                       "adapter": "robot", "weight": 5, "policy_version": "practice-servo" if hook else "practice",
                       "policy_correction_mm": [0.0, 0.0], "explore_shift_mm": [0.0, 0.0],
                       "block_id": f"{cube['kind']}_block", "block_kind": cube["kind"],
                       "seen_mm": [round(cube["x"], 1), round(cube["y"], 1), round(float(cube.get("height") or 0.0), 1)],
                       "aim_mm": [round(cube["x"], 1), round(cube["y"], 1)], "target_id": f"spot_{k:03d}",
                       "target_mm": [spot[0], spot[1], round(float(cube.get("height") or 0.0), 1)],
                       "placed": sc["placed"], "reward": 1 if sc["placed"] else 0, "cause": sc["cause"],
                       "cause_detail": sc["detail"], "cause_rule": sc["cause"], "cause_diagnose": None,
                       "n_moves": len(frames), "duration_s": dur, "started_at": started, "touch_mode": "drafted",
                       "seed": seed, "sim": None, "correction_of": None,
                       "note": f"practice attempt {k} of {attempts}; place error {sc['place_err_mm']} mm"}
                review = None if sc["placed"] else {"cause": sc["cause"], "detail": sc["detail"], "by": "realarm.practice rule"}
                bdir = writer.write(row, frames, before_png, after_png, review)
                with open(os.path.join(folder, "extras", f"{attempt_id}.json"), "w") as f:
                    json.dump({"attempt_id": attempt_id, "bundle": os.path.relpath(bdir, folder), "plan": plan,
                               "find_before": _slim(res), "find_after": _slim(after), "score": sc,
                               "run": {k_: run.get(k_) for k_ in ("ok", "reason", "completed", "total",
                                                                  "max_readback_err_mm", "seconds", "stopped_at")},
                               "servo_looks": looks}, f, indent=1, default=str)
                srow = {"attempt": k, "attempt_id": attempt_id, "started_at": started, "kind": cube["kind"],
                        "seen_x": round(cube["x"], 1), "seen_y": round(cube["y"], 1),
                        "seen_conf": round(float(cube.get("confidence", 0.0)), 3), "target_x": spot[0],
                        "target_y": spot[1], "landed_x": (sc["landed"] or [None, None])[0],
                        "landed_y": (sc["landed"] or [None, None])[1], "place_err_mm": sc["place_err_mm"],
                        "placed": int(sc["placed"]), "cause": sc["cause"] or "", "cause_detail": sc["detail"] or "",
                        "run_ok": int(bool(run.get("ok"))), "run_reason": run.get("reason", ""),
                        "moves": len(frames), "duration_s": dur, "servo_looks": len(looks),
                        "servo_first_err_mm": servo_first, "servo_total_mm": servo_total,
                        "worst_readback_mm": run.get("max_readback_err_mm")}
                with open(summary_path, "a", newline="") as f:
                    csv.DictWriter(f, fieldnames=SUMMARY_FIELDS).writerow(srow)
                rows_out.append(srow)
                history.append({"kind": cube["kind"], "placed": sc["placed"]})
                log.event("attempt_end", attempt=k, placed=sc["placed"], cause=sc["cause"], err=sc["place_err_mm"],
                          run_ok=run.get("ok"), seconds=dur)
                out(f"  attempt {k}/{attempts}: {cube['kind']} -> {'PLACED' if sc['placed'] else 'FAILED'}"
                    f" ({sc['place_err_mm']} mm{'' if sc['placed'] else ', ' + str(sc['cause'])}) in {dur:.0f} s")
                if hook is not None and refine_every and k % refine_every == 0 and hasattr(hook, "refine"):
                    try:
                        rr = hook.refine()
                        log.event("refined", attempt=k, result=rr)
                        if isinstance(rr, dict) and rr.get("written"):
                            s2r = _reload_s2r(eyes) or s2r
                            out(f"  calibration refined from {rr.get('n')} looks: rms {rr.get('rms_before_mm')} -> "
                                f"{rr.get('rms_after_mm')} mm")
                    except Exception as e:                   # noqa: BLE001 -- learning never stops the arm
                        log.event("refine_failed", attempt=k, error=str(e))
                if not run.get("ok"):                     # readback, refusal, robot error, STOP, Ctrl+C, page
                    result = {"ok": False, "reason": f"attempt {k}: {run.get('reason')}"}
                    break
                streak = 0 if sc["placed"] else streak + 1
                if streak >= max_fail_streak:
                    result = {"ok": False, "reason": f"{streak} failed attempts in a row (last: {sc['cause']})"}
                    break
    except G.GateRefused as e:
        log.event("refused", gate=e.gate, text=e.text)
        log.close({"ok": False, "refused": e.gate})
        raise
    except PracticeStop as e:                         # before any motion: nothing to pick / no free spot
        log.event("refused", gate="practice", text=str(e))
        log.close({"ok": False, "refused": "practice"})
        raise G.GateRefused("practice", str(e))
    except Exception as e:
        if type(e).__name__ == "AutoRefused":
            log.event("refused", gate="auto", text=str(e))
            log.close({"ok": False, "refused": "auto"})
        else:
            log.event("error", error=f"{type(e).__name__}: {e}")
            log.close({"ok": False, "error": str(e)})
        raise
    except KeyboardInterrupt:
        try:
            link.halt()
        except Exception:
            pass
        result = {"ok": False, "reason": "Ctrl+C at the laptop"}
    finally:
        if gd is not None:
            gd.close()
        try:
            pc.__exit__(None, None, None)
        except Exception:
            pass
        if callable(getattr(servo_hook_factory, "close", None)):
            servo_hook_factory.close()
        if page is not None:
            page.state.update(status="DONE" if result.get("ok") else "STOPPED", reason=result.get("reason"))
            time.sleep(0.2)
            page.close()
    placed = sum(r["placed"] for r in rows_out)
    totals = {"ok": result["ok"], "reason": result["reason"], "attempts_run": len(rows_out),
              "placed": placed, "success_rate": round(placed / len(rows_out), 3) if rows_out else None,
              "mean_place_err_mm": round(sum(r["place_err_mm"] for r in rows_out if r["place_err_mm"] is not None) /
                                         max(1, sum(1 for r in rows_out if r["place_err_mm"] is not None)), 2)
              if rows_out else None,
              "folder": folder, "summary_csv": summary_path, "bundles": len(writer.written)}
    with open(os.path.join(folder, "session.json"), "w") as f:
        json.dump({**totals, "mode": mode, "seed": seed, "press_mm": press_mm, "hover_mm": hover_mm,
                   "place_tol_mm": place_tol_mm, "attempts_asked": attempts}, f, indent=1)
    log.close(totals)
    out(f"PRACTICE {'finished' if result['ok'] else 'STOPPED'}: {result['reason']}; placed {placed}/{len(rows_out)}. "
        f"Data: {folder}")
    return totals
