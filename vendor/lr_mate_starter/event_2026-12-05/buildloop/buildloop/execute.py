"""The build loop's hands (core agent, 5 Dec): plan file -> dry run -> (real mode only) the real run.

    hands = KitHands(mode="dry", session=sess)          # "sim" | "dry" | "real"
    res = hands.execute(plan, "placement 1")            # ExecResult
    hands.park()                                        # cup up and off the +X side, clear of the cameras

The ONLY way to the arm is the kit's existing one (as tools/run_bricks.py and tools/run_plan_t1.py do it):
  1. the plan is written to runs/buildloop/<session>/plans/<label>.json
  2. `python -m realarm dryrun PLAN` on the pretend controller (output logged).  If it fails, ExecResult(ok=False)
     is returned and NOTHING goes to the robot: the real command is not even built.
  3. mode "real" only: `python -m realarm run PLAN --real --deadman-start --vacuum none [--servo]` on the console
     itself (it needs a real terminal; realarm's own gates decide; T1, the arm only moves while the deadman is
     held).
Mode "sim" runs no subprocess at all: the plan goes to an injected simulator (buildloop.simworld.SimCell.run_plan).
Mode "dry" stops after the dry run.

Safety gates (issue #73 near miss at 13:17, review B1), before anything runs:
  * every mode: the plan must never turn the wrist while moving across, and turn more than 30 deg only at the
    safe height (brickplan.wrist_turn_problems; buildloop plans are made with World(turn_h=...));
  * real mode: no target past Y real_y_max (config buildloop.real_y_max, default 500: the +Y handrail);
  * real mode: the collision guard must be installed and pass the plan (`python -m collide check PLAN`;
    config buildloop.require_collision_guard, default true), else "Real runs are paused ...";
  * a real run that fails or is stopped HALTS these hands: nothing more is sent (no park, no retry).  The only
    thing left is cup_off(confirm): tools/cup_off.py on the console after a typed yes.

Every step plan gets the park move appended (brickplan.add_park; the plan format allows plain moves), so the
cameras can look straight after it; park() is the same move on its own, for the start of a session.
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import sys
import time
from typing import Callable, List, Optional

from realarm import config as C

from .types import ExecResult

ROOT = C.ROOT
MODES = ("sim", "dry", "real")
GUARD_MISSING = ("Real runs are paused until the collision guard is installed (issue #73). Dry runs and the pretend "
                 "cell still work.")
CUP_OFF = os.path.join("tools", "cup_off.py")
REAL_STOPPED = "REAL run stopped"                 # ExecResult.reason prefix: the arm moved (or started to) and stopped
HALTED = "halted: a real run stopped earlier, nothing more is sent"


def is_real_failure(r) -> bool:
    """A failed result where the REAL run started (or the hands have halted): never a planning refusal."""
    return (not r.ok) and (str(r.reason).startswith(REAL_STOPPED) or str(r.reason).startswith("halted"))


def newest_run_dir(root: str, since: float) -> Optional[str]:
    """The realarm run folder made by the real run that started at `since` (newest under runs/realarm/)."""
    base = os.path.join(root, "runs", "realarm")
    try:
        cands = [os.path.join(base, d) for d in os.listdir(base) if os.path.isdir(os.path.join(base, d))]
    except OSError:
        return None
    cands = [d for d in cands if os.path.getmtime(d) >= since - 1.0]
    return max(cands, key=os.path.getmtime) if cands else None


def _safe(label: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", label).strip("_")[:60] or "plan"


def default_runner(cmd: List[str], cwd: str, env: dict, log_path: Optional[str], inherit: bool) -> int:
    """Run one command.  inherit=False: output is shown and appended to log_path (like run_bricks.step).
    inherit=True: on the console itself (the real run needs a real terminal and the deadman countdown)."""
    if inherit:
        return subprocess.call(cmd, cwd=cwd, env=env)
    p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                         encoding="utf-8", errors="replace")
    with open(log_path, "a", encoding="utf-8") if log_path else open(os.devnull, "w") as f:
        for line in p.stdout:
            sys.stdout.write("    " + line)
            f.write(line)
    return p.wait()


class KitHands:
    """Hands for the build loop.  `sim`: an object with run_plan(plan, label) and park() (simworld.SimCell).
    `runner`: replaces subprocess for tests.  `plans_dir`: where plan files go (default the session's plans/)."""

    def __init__(self, mode: str = "dry", session=None, servo: bool = False, sim=None,
                 runner: Optional[Callable] = None, python: str = sys.executable, root: str = ROOT,
                 plans_dir: Optional[str] = None, say: Callable[[str], None] = print, append_park: bool = True):
        if mode not in MODES:
            raise ValueError(f"mode must be one of {', '.join(MODES)} (got {mode!r})")
        if mode == "sim" and sim is None:
            raise ValueError("sim mode needs a simulator (buildloop.simworld.SimCell)")
        self.mode, self.session, self.servo, self.sim = mode, session, bool(servo), sim
        self.runner = runner or default_runner
        self.python, self.root = python, root
        self.plans_dir = plans_dir or (session.plans if session is not None else
                                       os.path.join(root, "runs", "buildloop", "plans"))
        os.makedirs(self.plans_dir, exist_ok=True)
        self.say = say
        self.append_park = bool(append_park)
        self.plan_ends_parked = self.append_park      # the loop need not call park() after a step
        self.commands: List[List[str]] = []           # every command built (tests check no real one after a fail)
        self.n = 0
        self.cup_off_due = False                      # a real run stopped early: cup off (after a yes) only
        self.halted = ""                              # why the hands stopped for good ("" = not halted)
        self.last_run_dir = None
        from realarm import brickplan as BP
        self.require_guard = bool(BP.cell_option("require_collision_guard", True))
        self.real_y_max = float(BP.cell_option("real_y_max", 500.0))
        self.turn_h = BP.default_turn_h()

    # ------------------------------------------------------------------ helpers
    def _env(self) -> dict:
        return dict(os.environ, PYTHONUNBUFFERED="1", PYTHONPATH=self.root, PYTHONUTF8="1")

    def _log(self, line: str) -> None:
        if self.session is not None:
            self.session.text(line, say=False)

    def write_plan(self, plan: dict, label: str) -> str:
        self.n += 1
        path = os.path.join(self.plans_dir, f"{self.n:03d}_{_safe(label)}.json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(plan, f, indent=1)
        return path

    def dry_cmd(self, path: str) -> List[str]:
        return [self.python, "-m", "realarm", "dryrun", path]

    def real_cmd(self, path: str) -> List[str]:
        cmd = [self.python, "-m", "realarm", "run", path, "--real", "--deadman-start", "--vacuum", "none"]
        if self.servo:
            cmd.append("--servo")
        return cmd

    # ------------------------------------------------------------------ Hands
    # ------------------------------------------------------------------ safety checks (issue #73)
    def guard_ok(self, path: str, log_path: str) -> str:
        """'' when the collision guard is installed and passed this plan, else the reason (plain words)."""
        if not self.require_guard:
            return ""
        import importlib.util
        try:
            have = importlib.util.find_spec("collide") is not None and \
                importlib.util.find_spec("collide.__main__") is not None
        except (ImportError, ValueError):
            have = False
        if not have:
            return GUARD_MISSING
        cmd = [self.python, "-m", "collide", "check", path]
        self.commands.append(cmd)
        self._log("collision guard: python " + " ".join(cmd[1:]))
        rc = self.runner(cmd, self.root, self._env(), log_path, False)
        if rc != 0:
            return f"the collision guard refused the plan (exit {rc}): see {log_path}. Nothing was sent to the robot."
        return ""

    def y_problems(self, plan: dict) -> List[str]:
        """Real mode: no cup / flange target past real_y_max (the trolley's +Y handrail, issue #73)."""
        out = []
        for i, st in enumerate(plan.get("steps", [])):
            xyz = st.get("xyz_mm") or st.get("xyz")
            if xyz is not None and float(xyz[1]) > self.real_y_max:
                out.append(f"step {i + 1} ({st.get('op')}) goes to Y {float(xyz[1]):.0f}, past the real-run limit "
                           f"Y {self.real_y_max:.0f} (the +Y handrail)")
        return out

    def cup_off(self, confirm: Optional[Callable[[str], bool]] = None) -> bool:
        """After a real run stopped early: the kit's cup-off (tools/cup_off.py) on the console, the same T1 way,
        ONLY after a typed yes (confirm).  The one thing still allowed once the hands have halted."""
        if not self.cup_off_due:
            return True
        q = ("The real run stopped early, so the cup may still be on. Switch the cup off now with tools/cup_off.py "
             "(T1, hold the deadman)?")
        if confirm is None or not confirm(q):
            self._log("cup off NOT run (no yes): switch the cup off on the pendant (R[14] = 0)")
            self.say("Not switching the cup off: do it on the pendant (R[14] = 0).")
            return False
        self.cup_off_due = False
        script = os.path.join(self.root, CUP_OFF)
        if not os.path.isfile(script):
            self._log("the last real run stopped early; tools/cup_off.py is not here: switch the cup off on the "
                      "pendant (R[14] = 0) before going on")
            self.say("The last real run stopped early. tools/cup_off.py is not on this PC: switch the cup off on "
                     "the pendant before going on.")
            return False
        cmd = [self.python, script]
        self.commands.append(cmd)
        self._log("the last real run stopped early: cup off first: python " + CUP_OFF)
        self.say("The last real run stopped early: switching the cup off first (tools/cup_off.py).")
        rc = self.runner(cmd, self.root, self._env(), None, True)
        self._log(f"cup off finished (exit {rc})")
        return rc == 0

    def execute(self, plan: dict, label: str) -> ExecResult:
        t0 = time.monotonic()
        path = self.write_plan(plan, label)
        log_path = os.path.join(os.path.dirname(path), os.path.splitext(os.path.basename(path))[0] + "_dryrun.txt")
        from realarm import brickplan as BP
        wp = BP.wrist_turn_problems(plan, turn_h=self.turn_h)
        if wp:                                      # every mode: the wrist turns only in place at the safe height
            self._log("REFUSED (wrist turn, issue #73): " + "; ".join(wp[:3]))
            return ExecResult(False, 2, "refused: " + "; ".join(wp[:2]) + ". Nothing was sent to the robot.",
                              plan_path=path, secs=round(time.monotonic() - t0, 2))
        if self.halted:                             # a real run failed or was stopped: nothing more (review B1)
            return ExecResult(False, 4, f"{HALTED} ({self.halted})", plan_path=path)
        if self.mode == "real":
            yp = self.y_problems(plan)
            if yp:
                self._log("REFUSED (Y limit): " + "; ".join(yp[:3]))
                return ExecResult(False, 2, "refused: " + "; ".join(yp[:2]) + ". Nothing was sent to the robot.",
                                  plan_path=path, secs=round(time.monotonic() - t0, 2))
            why = self.guard_ok(path, log_path)
            if why:
                self._log("REFUSED: " + why)
                self.say(why)
                return ExecResult(False, 2, "refused: " + why, plan_path=path, log_path=log_path,
                                  secs=round(time.monotonic() - t0, 2))
        if self.mode == "sim":
            r = self.sim.run_plan(plan, label)
            self._log(f"sim ran {os.path.basename(path)}: {r.reason}")
            return ExecResult(r.ok, r.exit_code, r.reason, plan_path=path, log_path="",
                              secs=round(time.monotonic() - t0, 2))
        dcmd = self.dry_cmd(path)
        self.commands.append(dcmd)
        self._log("dry run: python " + " ".join(dcmd[1:]))
        rc = self.runner(dcmd, self.root, self._env(), log_path, False)
        if rc != 0:
            why = _last_reason(log_path) or f"exit {rc}"
            self._log(f"dry run FAILED ({why}): nothing was sent to the robot")
            return ExecResult(False, rc, f"dry run failed: {why}. Nothing was sent to the robot.", plan_path=path,
                              log_path=log_path, secs=round(time.monotonic() - t0, 2))
        if self.mode == "dry":
            return ExecResult(True, 0, "dry run passed (dry mode: nothing sent to the robot)", plan_path=path,
                              log_path=log_path, secs=round(time.monotonic() - t0, 2))
        # mode "real": the existing path, exactly as tools/run_bricks.py: the console itself, deadman start
        rcmd = self.real_cmd(path)
        self.commands.append(rcmd)
        self.say("Dry run PASSED.  Pendant: TOUCH2 running, T1, override 10 %.  Hold the deadman after the "
                 "countdown; release it or e-stop to stop.")
        self.say("    python " + " ".join(rcmd[1:]))
        self._log("REAL run: python " + " ".join(rcmd[1:]))
        started = time.time()
        rc = self.runner(rcmd, self.root, self._env(), None, True)
        self.last_run_dir = newest_run_dir(self.root, started)
        self._log(f"real run finished (exit {rc}); its own log: {self.last_run_dir or 'runs/realarm/ (newest)'}")
        if rc != 0:                               # stopped (deadman, readback, STOP) or failed: halt everything
            self.cup_off_due = True
            self.halted = f"the real run of {os.path.basename(path)} stopped (exit {rc})"
            return ExecResult(False, rc, f"{REAL_STOPPED} (exit {rc}). Nothing more will run this session.",
                              plan_path=path, log_path=self.last_run_dir or log_path,
                              secs=round(time.monotonic() - t0, 2))
        return ExecResult(True, 0, "real run done", plan_path=path, log_path=self.last_run_dir or log_path,
                          secs=round(time.monotonic() - t0, 2))

    def park(self) -> ExecResult:
        """Cup up to 300 mm and across to the PARK_CLEAR_T1 spot (120, 440), the same plan -> dry run -> real way."""
        if self.mode == "sim":
            return self.sim.park()
        from realarm import brickplan as BP
        try:
            plan = BP.plan_park()
        except BP.BrickPlanError as e:
            return ExecResult(False, 2, f"park plan refused: {e}")
        return self.execute(plan, "park")


def _last_reason(log_path: str) -> str:
    """The 'dry run FAILED: ...' line of a dry run's output, if there is one."""
    try:
        with open(log_path, encoding="utf-8", errors="replace") as f:
            lines = f.read().splitlines()
    except OSError:
        return ""
    for l in reversed(lines):
        if "dry run FAILED" in l:
            return l.split("dry run FAILED:", 1)[-1].strip()
    for l in reversed(lines):
        if l.strip():
            return l.strip()[:200]
    return ""
