"""python -m realarm <command>

  check    PLAN.json                 validate + print the run sheet (no robot, no simulator)
  dryrun   PLAN.json                 validate -> lab simulator -> pretend controller (TOUCH link) -> proof   [default]
  run      PLAN.json                 same as dryrun (the default is ALWAYS the pretend controller)
  run      PLAN.json --real          the REAL arm: Alastair only, T1, deadman + SHIFT, typed 'run on robot'
               [--host 192.168.1.10] [--vacuum manual|none] [--step] [--allow-policy-motion] [--batch N]
               [--mode t1|auto] [--vision-status F] [--offsets-file F] [--status-port 8810] [--override-cap 30]
               [--guard | --no-guard]   camera collision guard (default: settings collide.enabled; ON in AUTO)
  common options: --layout front_pr21|legacy_photo (default front_pr21), --touch-v2 (drafted R[14]/R[15] TOUCH:
               dry runs only until those pendant lines are on the robot)
  practice --real [--deadman-start] [--mode auto] --attempts N [--servo] [--guard | --no-guard]
                                     the REAL arm practises: look, pick a cube, put it at a free spot, look,
                                     score; every attempt saved for the team (realarm/practice.py)
  rehearse CHALLENGE.json [--set key=value ...] [--plan PLAN.json] [--batch N --reset random]
                                     whole mock challenge end to end
  pretend  [--port-file F]           start a pretend controller and keep it running (Ctrl+C ends it)
  read-pr21 --file POSREG.VA         parse a saved /MD/POSREG.VA (no robot access): PR[21] and the values to set
  stop                               create runs/realarm/STOP (every run stops before its next step)
  clear-stop                         remove it (after checking the cell)

AI agents: you may run check, dryrun, rehearse and pretend.  Never `run --real` (it refuses anyway).
"""
from __future__ import annotations

import argparse
import os
import sys
import time


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m realarm", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    def common(p):
        p.add_argument("--cube-set", default=None)
        p.add_argument("--layout", default=None, choices=("front_pr21", "legacy_photo"),
                       help="table layout (default front_pr21: in front of the robot round PR[21])")
        p.add_argument("--touch-v2", action="store_true", default=None,
                       help="plan for the DRAFTED TOUCH with R[14] cup / R[15] wrist angle (pretend only until those "
                            "lines are on the robot)")
    def guard_flags(p):
        g = p.add_mutually_exclusive_group()
        g.add_argument("--guard", dest="guard", action="store_true", default=None,
                       help="camera collision guard on every move (collide/guard.py, docs/COLLISION.md); default: "
                            "realarm/settings.json collide.enabled, and ON in AUTO")
        g.add_argument("--no-guard", dest="guard", action="store_false", help="no live collision guard")
    for name in ("check", "dryrun"):
        p = sub.add_parser(name)
        p.add_argument("plan")
        common(p)
        p.add_argument("--batch", type=int, default=None, help="N attempts of the plan (the proof covers all N)")
        if name == "dryrun":
            guard_flags(p)
    p = sub.add_parser("run")
    p.add_argument("plan")
    p.add_argument("--real", action="store_true", help="the REAL arm (gates: no AI agent, a terminal, validation, "
                                                       "a passing dry run, live pre-check, typed 'run on robot')")
    p.add_argument("--host", default=None, help="controller address (default realarm/settings.json real_host)")
    p.add_argument("--vacuum", choices=("none", "manual"), default="manual",
                   help="TOUCH has no vacuum output: manual (default) = the operator switches RO[1]; none = touch only")
    p.add_argument("--step", action="store_true", help="press Enter before each move")
    p.add_argument("--servo", action="store_true",
                   help="camera closed loop at each pick / place hover (realcam/servo.py: tool markers 48/49 on the "
                        "pole cameras; corrections capped at 15 mm a move, 20 mm in all, each pre-checked and read back)")
    p.add_argument("--deadman-start", action="store_true",
                   help="T1 only: no typed phrase; starting this command is the approval (countdown, then hold the deadman)")
    p.add_argument("--batch", type=int, default=None,
                   help="N attempts under ONE typed approval (needs a dry run with the same --batch N)")
    p.add_argument("--mode", choices=("t1", "auto"), default="t1",
                   help="t1 (default: deadman held) or auto (typed checklist, camera + status-page monitors, "
                        "bounded offsets, parks on a soft stop): docs/SATURDAY_RUNBOOK.md 'AUTO phase'")
    p.add_argument("--vision-status", default=os.path.join("runs", "realarm", "vision_status.json"),
                   help="AUTO: the camera tool's status file {t, sheet_seen, holding}")
    p.add_argument("--offsets-file", default=os.path.join("runs", "realarm", "offsets.json"),
                   help="AUTO: per-part XY offsets from the learning loop (bounded: 10 mm, 3 mm per update)")
    p.add_argument("--status-port", type=int, default=8810)
    p.add_argument("--override-cap", type=float, default=30.0)
    p.add_argument("--allow-policy-motion", action="store_true",
                   help="let a learned-policy plan move the real arm (otherwise shadow mode)")
    guard_flags(p)
    common(p)
    p = sub.add_parser("rehearse")
    p.add_argument("challenge", nargs="?", default=None, help="a realarm challenge spec (realarm/challenges/*.json)")
    p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    p.add_argument("--plan", default=None, help="use this plan (e.g. from the challenge framework) instead of ours")
    p.add_argument("--from-challenge", default=None, metavar="ID",
                   help="run the team's challenge framework (python -m challenge) for this spec id and rehearse its plan")
    p.add_argument("--layout-json", default=None, help="with --from-challenge: the camera's layout")
    p.add_argument("--clamp-travel", action="store_true",
                   help="lower plain move steps over the TOUCH height cap to the cap (new plan file, changes listed)")
    p.add_argument("--layout", default=None, choices=("front_pr21", "legacy_photo"))
    p.add_argument("--touch-v2", action="store_true", default=None)
    p.add_argument("--batch", type=int, default=None, help="N attempts in one plan")
    p.add_argument("--reset", default=None, choices=("random",),
                   help="after each attempt, put the cubes back at new random places inside TOUCH's box")
    p = sub.add_parser("practice", help="the real arm practises pick-and-place on its own (realarm/practice.py)")
    p.add_argument("--real", action="store_true", help="required: practice only runs on the real arm")
    p.add_argument("--attempts", type=int, required=True)
    p.add_argument("--host", default=None)
    p.add_argument("--mode", choices=("t1", "auto"), default="t1")
    p.add_argument("--deadman-start", action="store_true")
    p.add_argument("--servo", action="store_true", help="camera closed loop over each target (realcam/servo.py)")
    p.add_argument("--vacuum", choices=("none", "manual"), default="none")
    p.add_argument("--seed", type=int, default=None)
    guard_flags(p)
    p.add_argument("--status-port", type=int, default=8810)
    p.add_argument("--override-cap", type=float, default=30.0)
    common(p)
    p = sub.add_parser("read-pr21", help="parse a saved POSREG.VA file (no robot access) and print what to set")
    p.add_argument("--file", required=True)
    p = sub.add_parser("pretend")
    p.add_argument("--port-file", default=None)
    sub.add_parser("stop")
    sub.add_parser("clear-stop")
    a = ap.parse_args(argv)

    from . import config as C
    if a.cmd == "check":
        from .core import check
        r = check(a.plan, C.load(cube_set=a.cube_set, layout=a.layout, touch_v2=a.touch_v2))
        return 0 if r["ok"] else 2
    if a.cmd == "dryrun" or (a.cmd == "run" and not a.real):
        from .core import dryrun
        if a.cmd == "run":
            print("(no --real: dry run on the pretend controller)")
        r = dryrun(a.plan, C.load(cube_set=a.cube_set, layout=a.layout, touch_v2=a.touch_v2), batch=a.batch,
                   guard=getattr(a, "guard", None))
        return 0 if r["ok"] else 2
    if a.cmd == "run":
        from .core import real_run
        from .gates import GateRefused
        cfg = C.load(cube_set=a.cube_set, layout=a.layout, touch_v2=a.touch_v2)
        host = a.host or cfg["realarm"]["real_host"]
        try:
            r = real_run(a.plan, host, vacuum=a.vacuum, allow_policy_motion=a.allow_policy_motion,
                         step_confirm=a.step, deadman_start=a.deadman_start, cfg=cfg, batch=a.batch, mode=a.mode,
                         servo=a.servo, guard=a.guard,
                         auto_opts={"vision_file": a.vision_status, "offsets_file": a.offsets_file,
                                    "status_port": a.status_port, "override_cap": a.override_cap})
        except GateRefused as e:
            print(f"REFUSED {e}")
            return 3
        return 0 if r.get("ok") else 2
    if a.cmd == "practice":
        if not a.real:
            ap.error("practice moves the real arm: add --real (the pretend version is tests/test_practice.py)")
        from .gates import GateRefused
        from .practice import default_servo_factory, practice_run
        cfg = C.load(cube_set=a.cube_set, layout=a.layout, touch_v2=a.touch_v2)
        from realcam.eyes import RealEyes
        eyes = RealEyes(cube_set=a.cube_set, roles=("A", "B"))
        fac = default_servo_factory(eyes) if a.servo else None
        try:
            r = practice_run(a.host or cfg["realarm"]["real_host"], attempts=a.attempts, mode=a.mode,
                             deadman_start=a.deadman_start, servo_hook_factory=fac, eyes=eyes, cfg=cfg,
                             vacuum=a.vacuum, seed=a.seed, guard=a.guard,
                             auto_opts={"status_port": a.status_port, "override_cap": a.override_cap})
        except GateRefused as e:
            print(f"REFUSED {e}")
            return 3
        finally:
            eyes.close()
        return 0 if r.get("ok") else 2
    if a.cmd == "rehearse":
        from .rehearse import rehearse
        if not a.challenge and not a.from_challenge and not a.plan:
            ap.error("rehearse needs a challenge spec, --plan or --from-challenge")
        r = rehearse(a.challenge, a.set, a.plan, from_challenge_id=a.from_challenge, layout_json=a.layout_json,
                     clamp=a.clamp_travel, layout=a.layout, touch_v2=a.touch_v2, batch=a.batch, reset=a.reset)
        return 0 if r["dryrun"]["ok"] else 2
    if a.cmd == "read-pr21":
        from .tools import read_pr21
        return read_pr21(a.file)
    if a.cmd == "pretend":
        from .pretend import PretendController
        with PretendController(C.load(), realtime=True) as pc:
            print(f"pretend controller (stand-in TOUCH on the virtual R-30iA) at http://{pc.host}/")
            print(f"  drive it with the lab:  python -m lab.server --robot web://{pc.host}")
            if a.port_file:
                with open(a.port_file, "w") as f:
                    f.write(str(pc.port))
            try:
                while True:
                    time.sleep(1)
            except KeyboardInterrupt:
                pass
        return 0
    from .runner import STOP_FILE
    if a.cmd == "stop":
        os.makedirs(os.path.dirname(STOP_FILE), exist_ok=True)
        with open(STOP_FILE, "w") as f:
            f.write(time.strftime("%Y-%m-%d %H:%M:%S"))
        print(f"STOP set ({STOP_FILE}): runs stop before their next step. The deadman is the real stop.")
        return 0
    if a.cmd == "clear-stop":
        if os.path.exists(STOP_FILE):
            os.remove(STOP_FILE)
        print("STOP cleared")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
