"""Hand the primitive moves to a TouchLink one at a time, with checks before and after each one.

Before each move:   STOP file / stop flag; where the arm is now vs where the last move left it (drift);
                    the laptop pre-check again from the real current position (lab/precheck.py TargetCheck)
After each move:    read back; more than readback.tolerance_mm from the target -> R[10] = 0 and the run ends
Vacuum steps:       TOUCH (2 Dec read-back) has no vacuum output.  vacuum="manual" (the real-run default): the
                    OPERATOR switches RO[1] on the pendant and types done; vacuum="none": logged and skipped
                    (touch-only run; the dry run uses this).  --touch-v2 (3 Dec DRAFT, pretend only until the lines
                    are on the robot): R[14] = 1 grip / 2 let go, sent with a zero-length move.
Checks:             readback against the checkpoint pose.

The same function runs the pretend controller (dry run) and the real arm; the callers decide which link it
gets, and only realarm/gates.py lets a real link through.
"""
from __future__ import annotations

import inspect
import math
import os
import time
from typing import Callable, List, Optional

from lab.precheck import TargetCheck
from lab.robots import RobotError

from .config import RUNS
from .touch import TouchLink

STOP_FILE = os.path.join(RUNS, "STOP")


SERVO_DEFAULTS = {"tol_mm": 1.5, "max_iter": 3, "max_step_mm": 15.0, "max_total_mm": 20.0}
HOVER_LABELS = ("pick: hover", "place: hover")


def _takes_arrived(fn) -> bool:
    """Does on_hover take the arrival time (keyword `arrived`, or **kwargs)?  Older hooks get 4 arguments."""
    try:
        ps = inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False
    return "arrived" in ps or any(p.kind == inspect.Parameter.VAR_KEYWORD for p in ps.values())


def _hover_loop(row, pose, link, chk, tol, sv, on_hover, log, i, arrived: Optional[float] = None) -> dict:
    """Look, move by the correction (capped), look again: until under tol_mm or max_iter moves.  Never more than
    max_step_mm per move or max_total_mm in all; a bigger correction stops the run (something is badly off).
    arrived: time.monotonic() when the hover move's readback came back; every later look gets the time its own
    correction move was read back, so the eyes can insist on pictures taken after the arm got there."""
    pass_t = _takes_arrived(on_hover)
    t_arr = time.monotonic() if arrived is None else arrived
    cur = list(pose)
    total = [0.0, 0.0]
    worst = 0.0
    tol_s, n_max = float(sv["tol_mm"]), int(sv["max_iter"])
    step_cap, total_cap = float(sv["max_step_mm"]), float(sv["max_total_mm"])
    out = {"stop": None, "pose": cur, "total": total, "worst": 0.0}
    for it in range(n_max + 1):
        try:
            ans = (on_hover(row, link, it, list(cur), arrived=t_arr) if pass_t
                   else on_hover(row, link, it, list(cur)))
        except Exception as e:                  # noqa: BLE001 -- the eyes failing never moves the arm
            log.event("servo_error", step=i, it=it, error=f"{type(e).__name__}: {e}")
            ans = None
        if not ans or ans.get("corr") is None:
            log.event("servo_blind", step=i, it=it, note="no camera answer: carrying on with the plan pose"
                      if it == 0 else "no camera answer: keeping the correction so far")
            break
        c = [float(ans["corr"][0]), float(ans["corr"][1])]
        e = math.hypot(*c)
        log.event("servo_look", step=i, it=it, corr_mm=[round(v, 3) for v in c], err_mm=round(e, 3),
                  source=ans.get("source"), how=ans.get("how"), total_mm=[round(v, 3) for v in total])
        if e < tol_s:
            log.event("servo_done", step=i, it=it, err_mm=round(e, 3), total_mm=[round(v, 3) for v in total])
            break
        if it == n_max:
            log.event("servo_unconverged", step=i, err_mm=round(e, 3), total_mm=[round(v, 3) for v in total],
                      note=f"still {e:.1f} mm after {n_max} moves: carrying on with the correction so far")
            break
        need = [total[0] + c[0], total[1] + c[1]]      # the whole correction from the plan pose
        if math.hypot(*need) > total_cap:
            log.event("servo_refused", step=i, it=it, total_mm=[round(v, 2) for v in need], cap_mm=total_cap)
            out["stop"] = (f"#{i + 1}: the camera says the cup is {math.hypot(*need):.1f} mm from the planned target "
                           f"(limit {total_cap:.0f} mm): stopped (check the cameras / sheet2robot)")
            return out
        if e > step_cap:
            c = [v * step_cap / e for v in c]
        new_total = [total[0] + c[0], total[1] + c[1]]
        tgt = list(cur)
        tgt[0] += c[0]
        tgt[1] += c[1]
        r = chk.check(tgt, cur)
        if not r["ok"]:
            log.event("precheck_refused", step=i, servo_it=it, problems=r["problems"])
            out["stop"] = f"#{i + 1} camera correction refused by the laptop pre-check: " + "; ".join(
                str(p) for p in r["problems"])
            return out
        log.event("servo_send", step=i, it=it, target=tgt, move_mm=[round(v, 3) for v in c])
        res = link.move(tgt)
        t_arr = time.monotonic()                    # the readback confirmed it: pictures must be newer
        log.event("readback", step=i, servo_it=it, **res)
        worst = max(worst, res["err_mm"])
        out["worst"] = worst
        if res["err_mm"] > tol:
            out["stop"] = (f"#{i + 1}: readback {res['err_mm']:.2f} mm from the corrected target "
                           f"(limit {tol} mm): stopped")
            out["pose"] = tgt
            return out
        cur, total = tgt, new_total
        out["pose"], out["total"] = cur, total
    out["worst"] = worst
    return out


def stop_requested() -> bool:
    return os.path.exists(STOP_FILE)


def run_prims(rows: List[dict], link: TouchLink, cfg, log, *, profile: str = "touch", vacuum: str = "none",
              ask: Optional[Callable[[str], str]] = None, stop_flag=None, wait_scale: float = 1.0,
              step_confirm: bool = False, monitor: Optional[Callable[[], Optional[str]]] = None,
              on_pick: Optional[Callable[[dict], Optional[str]]] = None,
              on_hover: Optional[Callable] = None, guard=None) -> dict:
    """monitor(): called before every step; a string ends the run (AUTO: UI heartbeat, camera, STOP page).
    guard: collide.guard.Guard (--guard, collide.enabled, AUTO): may refuse a move before it is sent and end the run
    after a move or between steps (camera collision guard).  None (the default) = exactly the behaviour without it.
    on_pick(row): called after a pick's rise; a string ends the run (AUTO: 3 failed picks in a row).
    on_hover(row, link, it, pose[, arrived=t]): camera closed loop (realcam/servo.py), called after a "pick: hover" /
    "place: hover" move (and after each correction move); hooks that take `arrived` get time.monotonic() of the
    readback that confirmed the arm got there, so they can use only pictures taken after it; returns {"corr": [dx, dy] robot mm} or None (could not see).  Small corrections are sent
    as extra moves (each one pre-checked and read back), and the step's later moves are shifted by the total."""
    tol = float(cfg["realarm"]["readback"]["tolerance_mm"])
    sv = dict(SERVO_DEFAULTS, **((cfg.get("realarm") or {}).get("servo") or {}))
    shift = {}                # plan step -> [dx, dy] the camera loop moved its hover by
    chk = TargetCheck(cfg, profile)
    last_target = None
    worst = 0.0
    done = 0
    t0 = time.monotonic()

    def end(ok, reason, i=None):
        if not ok:
            link.halt()
        res = {"ok": ok, "reason": reason, "completed": done, "total": len(rows), "stopped_at": i,
               "max_readback_err_mm": round(worst, 3), "seconds": round(time.monotonic() - t0, 2)}
        log.event("run_end", **res)
        return res

    merged = set()            # vacuum rows already done with the move before them (TOUCH2: R[14] goes with the move)
    for k, row in enumerate(rows):
        i = row["i"]
        if i in merged:
            log.event("cup_v2_merged", step=i, on=row.get("vacuum"))
            continue
        if stop_requested() or (stop_flag is not None and stop_flag.is_set()):
            return end(False, "STOP requested (runs/realarm/STOP or stop button)", i)
        if not row.get("ok", True):
            return end(False, f"step #{i + 1} did not pass validation", i)
        if monitor is not None:
            why = monitor()
            if why:
                log.event("monitor_stop", step=i, reason=why)
                return end(False, why, i)
        if guard is not None:
            why = guard.between_steps(row, log)
            if why:
                return end(False, why, i)
        kind = row["kind"]
        try:
            if kind == "move":
                pose = list(row["pose"])
                sh = shift.get(row.get("step"))
                if sh:
                    pose[0] += sh[0]
                    pose[1] += sh[1]
                    log.event("servo_shift", step=i, plan_step=row.get("step"), shift_mm=[round(v, 3) for v in sh],
                              planned=row["pose"], target=pose)
                lr = getattr(link, "last_rb", None)        # the readback a moment ago IS the live position
                cur = list(lr[1]) if (lr and last_target is not None and time.monotonic() - lr[0] < 1.5) else link.pose()
                if last_target is not None:
                    drift = math.dist(cur[:3], last_target[:3])
                    if drift > tol:
                        log.event("drift", step=i, err_mm=round(drift, 3), at=cur, expected=last_target)
                        return end(False, f"before #{i + 1}: the arm is {drift:.1f} mm from where the last move "
                                          f"left it (moved by hand or another program?)", i)
                r = chk.check(pose, cur)
                if not r["ok"]:
                    log.event("precheck_refused", step=i, problems=r["problems"])
                    return end(False, f"#{i + 1} refused by the laptop pre-check from the live position: "
                                      + "; ".join(r["problems"]), i)
                if guard is not None:
                    why = guard.before_move(row, cur, pose, log)
                    if why:
                        return end(False, f"#{i + 1} {why}", i)
                if step_confirm and ask is not None:
                    a = ask(f"#{i + 1} {row['label']}: Enter to send, anything else stops: ")
                    if a.strip():
                        return end(False, "operator stopped at a step prompt", i)
                log.event("send", step=i, label=row["label"], target=pose, R11=row["touch"]["R11"],
                          R12=row["touch"]["R12"], R13=row["touch"]["R13"], expected_joints=row.get("joints_pendant"))
                nxt = rows[k + 1] if k + 1 < len(rows) else None
                cup_now = None
                if (getattr(link, "v2", False) and row.get("contact") and nxt is not None and nxt["kind"] == "vacuum"
                        and nxt.get("ok", True)):
                    cup_now = 1 if nxt["vacuum"] else 2     # grip / let go on arrival (TOUCH2 switches after the move)
                    merged.add(nxt["i"])
                res = link.move(pose, cup=cup_now) if cup_now is not None else link.move(pose)
                t_arr = time.monotonic()            # arrival confirmed by the readback (camera servo cut-off)
                if cup_now == 2:
                    link.cup = 0
                worst = max(worst, res["err_mm"])
                log.event("readback", step=i, **res)
                last_target = list(pose)
                if res["err_mm"] > tol:
                    return end(False, f"#{i + 1}: readback {res['err_mm']:.2f} mm from the target (limit {tol} mm): "
                                      f"stopped", i)
                if guard is not None:
                    why = guard.after_move(row, pose, t_arr, cup_now, log)
                    if why:
                        done += 1
                        return end(False, f"after #{i + 1}: {why}", i)
                if on_hover is not None and str(row.get("label", "")).startswith(HOVER_LABELS):
                    sres = _hover_loop(row, pose, link, chk, tol, sv, on_hover, log, i, arrived=t_arr)
                    worst = max(worst, sres["worst"])
                    if sres["stop"]:
                        return end(False, sres["stop"], i)
                    last_target = sres["pose"]
                    if sres["total"] != [0.0, 0.0]:
                        shift[row.get("step")] = sres["total"]
                if on_pick is not None and (row.get("expect") or {}).get("holding") is True:
                    why = on_pick(row)
                    if why:
                        log.event("pick_stop", step=i, reason=why)
                        done += 1
                        return end(False, why, i)
            elif kind == "vacuum":
                if getattr(link, "v2", False):
                    if last_target is None:
                        return end(False, f"#{i + 1}: a cup step before any move", i)
                    code = 1 if row["vacuum"] else 2
                    res = link.move(last_target, cup=code)
                    log.event("cup_v2", step=i, **res)
                    if not row["vacuum"]:
                        link.cup = 0           # after the let-go puff the cup stays off
                    if res["err_mm"] > tol:
                        return end(False, f"#{i + 1}: readback {res['err_mm']:.2f} mm off at the cup step", i)
                elif vacuum == "manual" and ask is not None:
                    want = "ON" if row["vacuum"] else "OFF"
                    a = ask(f"#{i + 1} OPERATOR: switch RO[1] {want} on the pendant (I/O > Robot), then type done: ")
                    log.event("vacuum_manual", step=i, on=row["vacuum"], answer=a.strip())
                    if a.strip().lower() != "done":
                        return end(False, "operator did not confirm the vacuum step", i)
                else:
                    log.event("vacuum_skipped", step=i, on=row["vacuum"],
                              note="TOUCH has no vacuum output: touch-only run (use --vacuum manual to switch it by hand)")
                if guard is not None:
                    guard.after_cup(row, bool(getattr(link, "v2", False) or (vacuum == "manual" and ask is not None)),
                                    log)
            elif kind == "wait":
                time.sleep(max(0.0, float(row["seconds"]) * wait_scale))
                log.event("wait", step=i, seconds=row["seconds"])
            elif kind == "check":
                if row.get("pose"):
                    cur = link.pose()
                    err = math.dist(cur[:3], row["pose"][:3])
                    log.event("check", step=i, err_mm=round(err, 3), at=cur)
                    if err > tol:
                        return end(False, f"checkpoint #{i + 1}: the arm is {err:.1f} mm from it", i)
                else:
                    log.event("check", step=i, note="no pose to check on the arm")
        except RobotError as e:
            log.event("robot_error", step=i, error=str(e))
            return end(False, f"#{i + 1}: {e}", i)
        except KeyboardInterrupt:
            log.event("interrupted", step=i)
            return end(False, "Ctrl+C at the laptop (R[10] set to 0; the deadman is the real stop)", i)
        done += 1
    return end(True, "all steps done")
