"""check / dry run / real run of one plan file.  The command line is realarm/__main__.py.

  check(plan_path)            validate + run sheet (no robot, no simulator)
  dryrun(plan_path)           validate -> lab simulator -> pretend controller over the TOUCH web link ->
                              run sheet + proof record (DEFAULT; never touches the real arm)
  real_run(plan_path, ...)    only through every gate in realarm/gates.py
"""
from __future__ import annotations

import json
import os
import re
import shutil
import sys
import time
from typing import Callable, Optional

from . import config as C
from . import gates as G
from . import plan as P
from .runlog import RunLog
from .sheet import run_sheet
from .validate import validate


def _run_dir(mode: str, name: str) -> str:
    safe = re.sub(r"[^A-Za-z0-9_.-]+", "_", name)[:40] or "plan"
    d = os.path.join(C.RUNS, f"{time.strftime('%Y%m%d_%H%M%S')}_{mode}_{safe}")
    n = 1
    base = d
    while os.path.exists(d):
        n += 1
        d = f"{base}_{n}"
    os.makedirs(d)
    return d


def _write(folder, name, obj):
    p = os.path.join(folder, name)
    with open(p, "w", encoding="utf-8") as f:
        if isinstance(obj, str):
            f.write(obj)
        else:
            json.dump(obj, f, indent=1, default=str)
    return p


def _batch_key(plan_path: str, plan: dict) -> str:
    """The proof key: the plan file's hash, plus the number of attempts when it is a batch."""
    n = P.attempts_in(plan)
    return P.plan_sha(plan_path) + (f"x{n}" if n > 1 else "")


def run_attempts(rows, link, cfg, log, folder, **kw) -> dict:
    """Run the rows attempt by attempt.  Each attempt has its own log (folder/attempt_NN/log.jsonl + .mcap) and
    result; the first attempt that does not finish ends the batch (STOP, Ctrl+C, readback, refusal).  Every
    step still goes through run_prims' checks."""
    from .runner import run_prims, stop_requested
    groups = {}
    for r in rows:
        groups.setdefault(int(r.get("attempt", 1)), []).append(r)
    res_all, worst, done = [], 0.0, 0
    total = len(rows)
    for k in sorted(groups):
        if stop_requested():
            log.event("batch_stopped", before_attempt=k, reason="STOP file")
            break
        alog = RunLog(os.path.join(folder, f"attempt_{k:02d}")) if len(groups) > 1 else log
        if alog is not log:
            alog.event("attempt_start", attempt=k, of=len(groups), steps=len(groups[k]))
        log.event("attempt_start", attempt=k, of=len(groups))
        try:
            r = run_prims(groups[k], link, cfg, alog, **kw)
        finally:
            if alog is not log:
                alog.close()
        r["attempt"] = k
        res_all.append(r)
        worst = max(worst, r.get("max_readback_err_mm") or 0.0)
        done += r["completed"]
        log.event("attempt_end", attempt=k, ok=r["ok"], reason=r["reason"], completed=r["completed"])
        if not r["ok"]:
            break
    ok = bool(res_all) and len(res_all) == len(groups) and all(r["ok"] for r in res_all)
    last = res_all[-1] if res_all else {"reason": "STOP before the first attempt", "stopped_at": None}
    return {"ok": ok, "reason": f"all {len(groups)} attempt(s) done" if ok and len(groups) > 1 else last["reason"],
            "attempts": len(groups), "attempts_done": sum(1 for r in res_all if r["ok"]), "completed": done,
            "total": total, "max_readback_err_mm": round(worst, 3), "stopped_at": last.get("stopped_at"),
            "per_attempt": [{k: r[k] for k in ("attempt", "ok", "reason", "completed", "total", "max_readback_err_mm")}
                            for r in res_all]}


def check(plan_path: str, cfg=None, out=print) -> dict:
    cfg = cfg or C.load()
    plan = P.load(plan_path)
    rep = validate(plan, cfg)
    rep["tolerance_mm"] = cfg["realarm"]["readback"]["tolerance_mm"]
    sheet = run_sheet(plan, rep, _batch_key(plan_path, plan), C.cfg_hash(cfg))
    out(sheet)
    return {"ok": rep["ok"], "validation": rep, "sheet": sheet}


def dryrun(plan_path: str, cfg=None, parts=None, out=print, fault_dx_mm: float = 0.0, skip_sim: bool = False,
           folder: Optional[str] = None, batch: Optional[int] = None, guard: Optional[bool] = None) -> dict:
    """Validate, run in the lab simulator, run on the pretend controller, write the proof.  Never real.
    Validation always includes the static collision model (collide/guard.py static_check).  guard True (--guard
    only): the guard also checks every move on the pretend controller from its live position (static model only:
    the real cameras do not see the pretend arm)."""
    t0 = time.monotonic()
    cfg = cfg or C.load()
    plan = P.batch(P.load(plan_path), batch)
    sha, ch = _batch_key(plan_path, plan), C.cfg_hash(cfg)
    folder = folder or _run_dir("dryrun", plan.get("name", os.path.basename(plan_path)))
    os.makedirs(folder, exist_ok=True)
    shutil.copy(plan_path, os.path.join(folder, "plan.json"))
    log = RunLog(folder)
    log.event("start", mode="dryrun", plan=os.path.abspath(plan_path), plan_sha=sha, cfg_hash=ch,
              profile=cfg["hackathon"]["profile"])
    rep = validate(plan, cfg)
    rep["tolerance_mm"] = cfg["realarm"]["readback"]["tolerance_mm"]
    _write(folder, "validation.json", rep)
    log.event("validated", ok=rep["ok"], problems=rep["problems"], warnings=rep["warnings"], n_moves=rep["n_moves"])
    timing = {"validate_s": round(time.monotonic() - t0, 2)}
    sim = None
    if not skip_sim:
        from .simrun import sim_run
        t = time.monotonic()
        parts = parts if parts is not None else (plan.get("scene") or {}).get("parts")
        sim = sim_run(rep["prims"], cfg, parts)
        timing["sim_s"] = round(time.monotonic() - t, 2)
        _write(folder, "sim.json", sim)
        log.event("simulated", ok=sim["ok"], error=sim["error"], collisions=sim["collisions"], drops=sim["drops"],
                  holding_checks=sim["holding_checks"])
    pres = {"ok": False, "reason": "not run: the plan did not pass validation", "completed": 0,
            "total": len(rep["prims"]), "max_readback_err_mm": None}
    if rep["ok"]:
        from .pretend import PretendController
        from .runner import run_prims
        from .touch import TouchLink
        t = time.monotonic()
        with PretendController(cfg, fault_dx_mm=fault_dx_mm) as pc:
            log.event("pretend_controller", host=pc.host, note="virtual R-30iA running the stand-in TOUCH program")
            link = TouchLink(pc.link(), cfg)
            gkw = {}
            from collide.guard import Guard
            if guard is True:                       # only when asked: the pretend arm does not start where the real one does
                gkw["guard"] = Guard(cfg, name="dryrun")
                log.event("collide_guard_on", mode="dryrun", cameras=False)
            pres = run_attempts(rep["prims"], link, cfg, log, folder, profile=rep["profile"], vacuum="none",
                                wait_scale=0.0, **gkw)
            pres["alarms"] = pc.alarms()
        timing["pretend_s"] = round(time.monotonic() - t, 2)
    ok = bool(rep["ok"] and pres["ok"] and (sim is None or sim["ok"]))
    reason = pres["reason"] if rep["ok"] else "validation: " + "; ".join(rep["problems"][:3])
    if sim is not None and not sim["ok"] and rep["ok"] and pres["ok"]:
        reason = f"simulator: {sim['error'] or ''} {len(sim['collisions'])} collision(s), {len(sim['drops'])} drop(s), " \
                 f"{sum(1 for c in sim['holding_checks'] if not c['ok'])} holding check(s) failed".strip()
    proof = {"ok": ok, "reason": reason, "completed": pres.get("completed"), "total": pres.get("total"),
             "max_readback_err_mm": pres.get("max_readback_err_mm"), "sim_ok": None if sim is None else sim["ok"],
             "folder": folder, "plan": os.path.abspath(plan_path)}
    proof_file = G.write_proof(sha, ch, proof)
    sheet = run_sheet(plan, rep, sha, ch, proof=proof, sim=sim)
    _write(folder, "run_sheet.md", sheet)
    timing["total_s"] = round(time.monotonic() - t0, 2)
    res = {"ok": ok, "reason": reason, "plan_sha": sha, "cfg_hash": ch, "folder": folder, "proof": proof_file,
           "validation_ok": rep["ok"], "sim_ok": None if sim is None else sim["ok"], "pretend": pres, "timing": timing,
           "problems": rep["problems"], "warnings": rep["warnings"], "mcap": log.mcap_path}
    _write(folder, "result.json", res)
    log.close({"ok": ok, "reason": reason, "timing": timing})
    out(f"dry run {'PASSED' if ok else 'FAILED'}: {reason}")
    if pres.get("attempts", 1) > 1:
        out(f"  batch: {pres.get('attempts_done')}/{pres.get('attempts')} attempts on the pretend controller")
    out(f"  validation {'ok' if rep['ok'] else 'REFUSED'}, simulator "
        f"{'-' if sim is None else ('ok' if sim['ok'] else 'FAILED')}, pretend controller "
        f"{pres.get('completed')}/{pres.get('total')} steps, worst readback {pres.get('max_readback_err_mm')} mm")
    if sim is not None and sim.get("note"):
        out(f"  note: {sim['note']}")
    for p in rep["problems"][:8]:
        out(f"  problem: {p}")
    out(f"  run sheet: {os.path.join(folder, 'run_sheet.md')}")
    out(f"  log: {log.path}" + (f" (+ {os.path.basename(log.mcap_path)})" if log.mcap_path else ""))
    return res


def real_run(plan_path: str, host: str, *, vacuum: str = "manual", allow_policy_motion: bool = False,
             step_confirm: bool = False, cfg=None, out=print, read: Callable[[str], str] = input,
             deadman_start: bool = False,
             env=None, isatty=None, robot_factory=None, batch: Optional[int] = None, mode: str = "t1",
             auto_opts: Optional[dict] = None, servo: bool = False, on_hover=None, guard: Optional[bool] = None,
             guard_obj=None) -> dict:
    """The REAL arm.  Every gate in gates.py, in order; any refusal returns before anything is sent.
    env / isatty / read / robot_factory exist so the tests can drive this against the PRETEND controller: when any
    of them is replaced, the link must be on this computer (127.0.0.1), so they cannot be used to skip a gate on the
    real arm.
    guard: the collision guard (collide/guard.py) for every move: True / False = --guard / --no-guard; None =
    realarm/settings.json collide.enabled (true since 5 Dec 13:45), and ON in AUTO (collide.auto_mode).  guard_obj: a ready-made Guard
    (tests).  Every plan's moves are also checked against the static collision model in validation (always)."""
    injected = env is not None or isatty is not None or read is not input or robot_factory is not None
    G.require_human(env, isatty)                                   # 1, 2
    cfg = cfg or C.load()
    plan = P.batch(P.load(plan_path), batch)
    sha, ch = _batch_key(plan_path, plan), C.cfg_hash(cfg)
    rep = validate(plan, cfg, profile="touch")
    rep["tolerance_mm"] = cfg["realarm"]["readback"]["tolerance_mm"]
    if cfg["hackathon"]["profile"] != "touch":
        raise G.GateRefused("profile", "real runs use the TOUCH profile only (realarm/settings.json profile)")
    tl = rep["touch"]
    if tl["v2"] and not (tl["robot_has_vacuum"] and tl["robot_has_wrist_angle"]):
        raise G.GateRefused("touch_v2", "--touch-v2 needs the drafted R[14] cup / R[15] angle lines ON the robot; "
                                        "controller_limits.touch.has_vacuum / has_wrist_angle are false in "
                                        "config/hackathon_cell.json. Run without --touch-v2 (manual vacuum, yaw ignored)")
    if not rep["ok"]:                                              # 3
        raise G.GateRefused("validate", "; ".join(rep["problems"][:5]))
    if mode not in ("t1", "auto"):
        raise G.GateRefused("mode", "mode is t1 or auto")
    if mode == "auto" and any(r["kind"] == "vacuum" for r in rep["prims"]) and not tl["v2"] and vacuum != "none":
        raise G.GateRefused("auto", "AUTO cannot ask for manual vacuum: use --touch-v2 (TOUCH2 on the robot) or "
                                    "--vacuum none (touch only)")
    proof = G.require_proof(sha, ch, float(cfg["realarm"]["proof"]["max_age_h"]))   # 4
    shadow = rep["learned"] and not allow_policy_motion            # 5
    G.require_no_stop()                                            # 6
    folder = _run_dir("REAL" if not shadow else "shadow", plan.get("name", os.path.basename(plan_path)))
    shutil.copy(plan_path, os.path.join(folder, "plan.json"))
    log = RunLog(folder)
    log.event("start", mode="real" if not shadow else "shadow", host=host, plan_sha=sha, cfg_hash=ch,
              proof=proof.get("when"), vacuum=vacuum)
    from lab.robots import WebRegisterRobot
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
    gd = None
    try:
        live = G.live_precheck(link, rep, cfg)                     # 7
        log.event("live_precheck", **live)
        gd = _guard_gate(rep, cfg, live, log, out, guard, guard_obj, mode, servo)   # 7b collision model / guard
        sheet = run_sheet(plan, rep, sha, ch, proof=proof)
        _write(folder, "run_sheet.md", sheet)
        out(sheet)
        out(f"\nLive: arm at {[round(v, 1) for v in live['pose'][:3]]}, R[10] = {live['R10']}, PR[21] = "
            f"{live['PR21']}; first move {live.get('first_move_mm')} mm.")
        if shadow:
            log.event("shadow", note="learned policy plan: checked and logged, nothing sent (--allow-policy-motion "
                                     "to move)")
            out("SHADOW MODE: learned-policy plan, nothing sent to the arm.")
            log.close({"ok": True, "shadow": True})
            return {"ok": True, "shadow": True, "folder": folder}
        n_att = P.attempts_in(plan)
        if mode == "auto":
            from .auto import checklist
            ans = checklist(read, out, float((auto_opts or {}).get("override_cap", 30.0)))
            log.event("auto_checklist", **ans)
        if n_att > 1:
            out(f"\nBATCH: this ONE approval covers {n_att} attempts in a row (every step still checked; STOP, "
                f"Ctrl+C or a readback mismatch ends the batch).")
        if deadman_start:                                          # 8 (T1 only): starting the file is the approval
            if mode != "t1":
                raise G.GateRefused("deadman_start", "--deadman-start is for T1 only; AUTO keeps its typed checklist")
            G.deadman_start(out)
            log.event("approved", phrase=None, by="T1 deadman start (Alastair started the run file; no typing)",
                      attempts=P.attempts_in(plan))
        else:
            G.ask_phrase(read)
            log.event("approved", phrase=G.PHRASE, by="typed at the laptop", attempts=P.attempts_in(plan))
        gkw = {} if gd is None else {"guard": gd}
        with G.MotionLock():
            if mode == "auto":
                res = run_auto(plan, rep, link, cfg, log, folder, vacuum=vacuum, read=read, out=out,
                               opts=auto_opts or {}, **gkw)
            else:
                hook = on_hover
                if hook is None and servo:
                    hook = _servo_hook(plan, cfg, log, out)
                try:
                    res = run_attempts(rep["prims"], link, cfg, log, folder, profile="touch", vacuum=vacuum,
                                       ask=read, step_confirm=step_confirm, on_hover=hook, **gkw)
                finally:
                    if hook is not None and hasattr(hook, "close"):
                        hook.close()
    except Exception as e:
        if gd is not None:
            gd.close()
        from .auto import AutoRefused
        if not isinstance(e, (G.GateRefused, AutoRefused)):
            raise
        if isinstance(e, AutoRefused):
            e = G.GateRefused("auto", str(e))
        log.event("refused", gate=e.gate, text=e.text)
        log.close({"ok": False, "refused": e.gate})
        raise e
    except KeyboardInterrupt:
        if gd is not None:
            gd.close()
        link.halt()
        log.event("interrupted")
        _cup_still_on(link, log, out)
        log.close({"ok": False, "reason": "Ctrl+C"})
        raise
    if gd is not None:
        gd.close()
        log.event("collide_summary", **gd.counts)
    _write(folder, "result.json", res)
    if not res["ok"]:
        _cup_still_on(link, log, out)
    log.close({"ok": res["ok"], "reason": res["reason"]})
    out(f"REAL run {'finished' if res['ok'] else 'STOPPED'}: {res['reason']} (log {log.path})")
    return {**res, "folder": folder}


CUP_ON_TEXT = "Suction is still ON (holding). scripts\\CUP_OFF.bat switches it off where the arm is - anything held drops."


def _cup_still_on(link, log, out) -> None:
    """After a real run that stopped early: say so if the valve is still gripping, i.e. the R[14] of the last move
    that ARRIVED (was read back) was 1.  A move that never arrived did not switch the valve (13:17: R[14] = 2 went
    out with the place descend, which never arrived, so the cup was still ON).  Nothing is sent to the robot."""
    if getattr(link, "v2", False) and getattr(link, "cup_arrived", 0) == 1:
        log.event("cup_still_on", last_arrived_R14=1, last_written_R14=getattr(link, "cup", None),
                  note="nothing sent after the stop; CUP_OFF.bat switches it off")
        out(CUP_ON_TEXT)


def _guard_gate(rep, cfg, live, log, out, guard, guard_obj, mode, servo):
    """7b: every move against the static collision model from the LIVE position (validation could not check the
    first move's path: it did not know where the arm is), then the live guard if it is wanted.  Refusals are
    GateRefused("collide" / "guard") before approval: nothing has been sent."""
    if (cfg["realarm"].get("collide") or {}).get("static_check", True):
        from collide.guard import refusal_text, static_check
        res = static_check(rep["prims"], cfg, start_pose=live["pose"])
        log.event("collide_static", ok=res["ok"], ms=res["ms"], bar_yaw=res["bar_yaw"], rails=res["rails"])
        if not res["ok"]:
            raise G.GateRefused("collide", "collision model, from where the arm is now: " + refusal_text(res))
    if guard_obj is not None:
        return guard_obj
    from collide.guard import GuardError, guard_wanted, load_cfg, make_guard, settings_block
    if not guard_wanted(cfg, guard, mode):
        return None
    gc = load_cfg(settings_block(cfg))
    cams = bool(gc.get("auto_cameras" if mode == "auto" else "cameras", True))
    if servo and cams:
        raise G.GateRefused("guard", "--servo and the camera collision guard both need the pole cameras: run with "
                                     "--no-guard, or set collide cameras false (static-only guard)")
    try:
        gd = make_guard(cfg, mode=mode, out=out, gcfg=gc)
    except GuardError as e:
        raise G.GateRefused("guard", str(e))
    log.event("collide_guard_on", mode=mode, cameras=gd.cams is not None, watch=gd.watch is not None,
              wrist=gd.wrist is not None, bar_yaw=gc.get("bar_yaw_world_deg"))
    return gd


def _servo_hook(plan, cfg, log, out):
    """realcam/servo.py HoverServo for this plan: per pick / place step, the target's sheet XY (plan "sheet_xy")."""
    from realcam.servo import hook_from_plan
    steps = P.normalise(plan, cfg["realarm"])["steps"]
    hook = hook_from_plan(steps)
    log.event("servo_on", steps=sorted(hook.targets), log_file=hook.log_file)
    if not hook.targets:
        out("--servo: no pick / place step has sheet_xy (re-plan with python -m realcam plan): servo looks skipped.")
    else:
        out(f"--servo: camera closed loop at {len(hook.targets)} hover(s) (tool markers 48/49).")
    return hook


SOFT_STOPS = ("STOP", "Ctrl+C", "status page", "heartbeat", "camera", "failed picks", "marker sheet")


def run_auto(plan, rep, link, cfg, log, folder, *, vacuum, read, out, opts, guard=None) -> dict:
    """AUTO batch (realarm/auto.py): per attempt, poll the offsets, re-validate from the live position, run with
    the monitors; on a soft stop park the arm with the cup in its policy state; on a hard fault do not move."""
    from lab.precheck import TargetCheck
    from .auto import OffsetEnvelope, StatusPage, pick_counter, shift_steps, vision_monitor
    from .runner import run_prims
    from .config import touch_limits
    st = cfg["realarm"]
    tol = float(st["readback"]["tolerance_mm"])
    env = OffsetEnvelope(opts.get("max_offset_mm", 10.0), opts.get("max_offset_step_mm", 3.0),
                         opts.get("offsets_file"))
    page = StatusPage(int(opts.get("status_port", 8810)), float(opts.get("heartbeat_s", 3.0)))
    vis = vision_monitor(opts["vision_file"], float(opts.get("camera_max_age_s", 3.0))) if opts.get("vision_file") \
        else (lambda: "AUTO needs the camera status file (--vision-status)")
    picks = pick_counter(opts.get("vision_file") or "", int(opts.get("max_failed_picks", 3)), log)
    steps_all = P.normalise(plan, st)["steps"]
    n = P.attempts_in(plan)
    page.state.update(status="WAITING for the status page", of=n)
    out(f"\nAUTO: open http://127.0.0.1:{page.port} (big status, any key = STOP) now.")
    t0 = time.monotonic()
    while page.last_beat is None and time.monotonic() - t0 < float(opts.get("page_wait_s", 60.0)):
        time.sleep(0.1)

    def monitor():
        return page.why_stop() or vis()

    results, reason, ok = [], "all attempts done", True
    try:
        for k in range(1, n + 1):
            page.state.update(status="RUNNING", attempt=k, step="", reason="")
            prop = env.poll()
            if prop:
                probs = env.check(prop)
                log.event("offsets_proposed", attempt=k, proposed=prop, problems=probs)
                if probs:
                    page.state.update(status="PAUSED: offsets outside the envelope", reason="; ".join(probs))
                    a = read(f"PAUSED before attempt {k}: " + "; ".join(probs) + ". Type keep (old offsets) or stop: ")
                    if a.strip().lower() != "keep":
                        ok, reason = False, "operator stopped at an offset pause (STOP)"
                        break
                else:
                    env.apply(prop)
                    log.event("offsets_applied", attempt=k, offsets=env.offsets)
            sub = {"name": f"{plan.get('name', 'plan')} attempt {k}", "source": plan.get("source", ""),
                   "steps": shift_steps([s_ for s_ in steps_all if int(s_.get("attempt", 1)) == k] if n > 1
                                        else steps_all, env.offsets)}
            live = link.pose()
            v = validate(sub, cfg, profile="touch", start_pose=live)
            if not v["ok"]:
                log.event("attempt_refused", attempt=k, problems=v["problems"])
                ok, reason = False, f"attempt {k} with the current offsets failed validation: {v['problems'][0]}"
                break
            alog = RunLog(os.path.join(folder, f"attempt_{k:02d}"))
            alog.event("attempt_start", attempt=k, of=n, offsets=env.offsets, mode="auto")
            try:
                r = run_prims(v["prims"], link, cfg, alog, profile="touch", vacuum=vacuum, ask=read,
                              monitor=monitor, on_pick=picks, **({} if guard is None else {"guard": guard}))
            finally:
                alog.close()
            r["attempt"] = k
            results.append(r)
            log.event("attempt_end", attempt=k, ok=r["ok"], reason=r["reason"])
            if not r["ok"]:
                ok, reason = False, r["reason"]
                break
    except KeyboardInterrupt:
        ok, reason = False, "Ctrl+C at the laptop"
    soft = not ok and any(w in reason for w in SOFT_STOPS)
    parked = None
    if soft:
        parked = _park(link, cfg, log, tol)
    elif not ok:
        link.halt()
        log.event("hard_stop", reason=reason, note="the arm is left where it stopped; nothing more is sent")
    page.state.update(status="DONE" if ok else ("STOPPED (parked)" if parked else "STOPPED"), reason=reason)
    time.sleep(0.2)
    page.close()
    worst = max([r.get("max_readback_err_mm") or 0.0 for r in results] + [0.0])
    return {"ok": ok, "reason": reason, "attempts": n, "attempts_done": sum(1 for r in results if r["ok"]),
            "completed": sum(r["completed"] for r in results), "total": len(rep["prims"]),
            "max_readback_err_mm": worst, "parked": parked, "soft_stop": soft, "offsets": env.offsets,
            "stopped_at": results[-1].get("stopped_at") if results else None}


def _park(link, cfg, log, tol) -> Optional[bool]:
    """Straight up to the height cap, then over PR[21]; the cup keeps its state (a held part stays held).
    Each move is pre-checked and read back; any problem leaves the arm where it is."""
    from lab.precheck import TargetCheck
    from .config import touch_limits
    tl = touch_limits(cfg)
    chk = TargetCheck(cfg, "touch")
    zc = chk.z_cap()
    try:
        cur = link.pose()
        wpr = list(cur[3:]) if not tl["v2"] else list(cur[3:])
        for tgt in ([cur[0], cur[1], zc] + wpr, [tl["pr21_xy"][0], tl["pr21_xy"][1], zc] + wpr):
            r = chk.check(tgt, link.pose())
            if not r["ok"]:
                log.event("park_refused", target=tgt, problems=r["problems"])
                return False
            res = link.move(tgt)
            log.event("park", **res)
            if res["err_mm"] > tol:
                link.halt()
                return False
        return True
    except Exception as e:                    # noqa: BLE001 -- never let parking raise past the stop
        log.event("park_failed", error=str(e))
        link.halt()
        return False
