"""The robot's position, READ-ONLY, polled into robot.jsonl on the session's clocks.

Pose: lab.robots.WebRegisterRobot(host).state() (HTTP GET of /KCL/show curpos; only state() is ever called).
Registers R[10]..R[15]: realcam.robotlink.RobotReader.numregs() (GET /MD/NUMREG.VA; its whitelist refuses
anything but read-only pages).  Nothing here writes a register or moves the arm.

One line per poll: {"t_mono", "t_mono_done", "t_wall", "ok", "pose": [X,Y,Z,W,P,R] mm/deg, "regs": {"10":..},
"err"}.  Robot unreachable: an "ok": false line when it goes down (then at most every 10 s) and polls slow to
1 Hz until it answers again; the cameras keep recording."""
from __future__ import annotations

import json
import math
import os
import threading
import time
from typing import Callable, Optional


def default_fns(host: str, timeout: float):
    from lab.robots import WebRegisterRobot
    from realcam.robotlink import RobotReader
    web = WebRegisterRobot(host, timeout=timeout)
    rr = RobotReader(host, timeout=timeout)

    def state():
        return web.state()["pose"]                  # read-only: GET /KCL/show curpos

    def regs():
        r = rr.numregs()                            # read-only: GET /MD/NUMREG.VA
        return {str(k): r.get(k) for k in range(10, 16)}
    return state, regs


class RobotPoller:
    def __init__(self, path: str, offset: float, hz: float = 4.0, regs_every: int = 2, host: str = "192.168.1.10",
                 timeout: float = 1.0, state_fn: Optional[Callable] = None, regs_fn: Optional[Callable] = None):
        self.path, self.offset = path, offset
        self.dt = 1.0 / max(0.1, float(hz))
        self.regs_every = int(regs_every or 0)
        if state_fn is None:
            state_fn, dflt_regs = default_fns(host, timeout)
            regs_fn = regs_fn or dflt_regs
        self.state_fn, self.regs_fn = state_fn, regs_fn
        self.n_ok = self.n_err = self.n = 0
        self.last_pose, self.last_err, self.up = None, None, None
        self._last_err_line = -1e9
        self._stop = threading.Event()
        self._fh = open(path, "a", encoding="utf-8")
        self.th = threading.Thread(target=self._run, name="capture-robot", daemon=True)
        self.th.start()

    def _write(self, rec: dict):
        try:
            self._fh.write(json.dumps(rec) + "\n")
            self._fh.flush()
        except ValueError:                          # closed while a slow poll was still out
            pass

    def _run(self):
        while not self._stop.is_set():
            t0 = time.monotonic()
            rec = {"t_mono": round(t0, 4)}
            try:
                pose = [None if (isinstance(v, float) and math.isnan(v)) else v for v in self.state_fn()]
                rec["pose"] = pose
                if self.regs_fn is not None and self.regs_every > 0 and self.n % self.regs_every == 0:
                    try:
                        rec["regs"] = self.regs_fn()
                    except Exception as e:          # noqa: BLE001
                        rec["regs_err"] = f"{type(e).__name__}: {e}"[:120]
                t1 = time.monotonic()
                rec.update(t_mono_done=round(t1, 4), t_wall=round(t0 + self.offset, 4), ok=True)
                self._write(rec)
                self.n_ok += 1
                self.last_pose, self.up = pose, True
            except Exception as e:                  # noqa: BLE001 -- robot unreachable: keep recording the cameras
                self.n_err += 1
                self.last_err = f"{type(e).__name__}: {e}"[:160]
                if self.up is not False or t0 - self._last_err_line > 10.0:
                    rec.update(t_mono_done=round(time.monotonic(), 4), t_wall=round(t0 + self.offset, 4),
                               ok=False, err=self.last_err)
                    self._write(rec)
                    self._last_err_line = t0
                self.up = False
            self.n += 1
            wait = (self.dt if self.up else max(self.dt, 1.0)) - (time.monotonic() - t0)
            self._stop.wait(max(0.0, wait))

    def status(self) -> str:
        if self.up is None:
            return "robot ?"
        if self.up:
            p = self.last_pose or []
            return "robot OK " + ("(" + ", ".join(f"{v:.0f}" for v in p[:3] if v is not None) + ")" if p else "")
        return f"robot DOWN ({self.n_err} failed polls)"

    def close(self):
        self._stop.set()
        self.th.join(3.0)
        try:
            self._fh.close()
        except Exception:                           # noqa: BLE001
            pass
