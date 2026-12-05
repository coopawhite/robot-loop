"""The TOUCH link with readback: one move at a time through lab/robots.py WebRegisterRobot, then read the
position back and compare.  Used unchanged for the pretend controller (dry run) and the real arm.

  link = TouchLink(WebRegisterRobot(host, port), cfg)
  link.pr21()            -> [x, y, z, w, p, r] read from /MD/POSREG.VA (None if not readable)
  link.r10()             -> TOUCH's handshake register (0 idle, 1 go, 2 done, 9 refused)
  link.move(pose)        -> {"target", "readback", "err_mm"}  (raises RobotError if TOUCH refuses or times out)
  link.halt()            -> R[10] = 0 (does NOT stop a move already under way: on the real arm, the deadman does)
"""
from __future__ import annotations

import math
import re
import time
from typing import List, Optional

from lab.robots import RobotError, WebRegisterRobot

from .config import touch_limits


class TouchLink:
    def __init__(self, robot: WebRegisterRobot, cfg, z_ref: Optional[float] = None, real: bool = False):
        self.robot = robot
        self.cfg = cfg
        tl = touch_limits(cfg)
        # the real arm's tool 1 reports the flange; the kit works in cup-tip Z (config real_z_offset_mm).
        # R[13] is a height above PR[21] so it is the same in both frames; only READS are shifted.
        self.dz = float(tl.get("real_z_offset", 0.0)) if real else 0.0
        self.z_ref = float(z_ref if z_ref is not None else tl["pr21_z"])
        self.r_ref = float(tl["pr21_wpr"][2])
        self.v2 = bool(tl["v2"])           # the 3 Dec DRAFT: R[14] cup, R[15] wrist angle (not on the robot yet)
        self.cup = 0                       # v2: what R[14] says now (0 off, 1 grip, 2 let go)
        self.cup_arrived = 0               # v2: R[14] of the last move that ARRIVED (read back) = the valve state
        self.timeout = float(cfg["realarm"]["touch"]["reply_timeout_s"])

    def pose(self) -> List[float]:
        p = list(self.robot.state()["pose"])
        if any(math.isnan(v) for v in p[:3]):
            raise RobotError("could not read the current position (/KCL/show curpos)")
        p[2] -= self.dz
        return p

    def r10(self) -> Optional[float]:
        return self.robot._regs().get(10)

    def pr21(self) -> Optional[List[float]]:
        txt = self.robot._get("/MD/POSREG.VA")
        m = re.search(r"\[1,\s*21\]\s*=(.*?)(?=\[1,\s*\d+\]|\Z)", txt, re.S)
        if not m:
            return None
        vals = dict(re.findall(r"([XYZWPR]):\s*(-?[\d.]+)", m.group(1)))
        if not all(k in vals for k in "XYZWPR"):
            return None
        out = [float(vals[k]) for k in "XYZWPR"]
        out[2] -= self.dz
        return out

    def move(self, pose, cup: Optional[int] = None) -> dict:
        """One TOUCH move.  v2 only: R[14] = cup (kept from the last call when None) and R[15] = the wrist angle
        (pose R minus PR[21]'s R) are written before R[10] = 1."""
        extra = {}
        if self.v2:
            if cup is not None:
                self.cup = int(cup)
            ang = ((float(pose[5]) - self.r_ref) + 180.0) % 360.0 - 180.0
            self.robot._write_reg(14, int(self.cup))
            self.robot._write_reg(15, round(ang, 2))
            extra = {"R14": self.cup, "R15": round(ang, 2)}
            self.robot._expect_extra = {14: float(self.cup), 15: float(round(ang, 2))}
        self.robot.move_linear(list(pose), z_ref=self.z_ref, timeout=self.timeout)
        if self.v2:
            self.cup_arrived = int(self.cup)   # TOUCH2 switches the valve only when the move arrives
        rb = self.pose()
        self.last_rb = (time.monotonic(), list(rb))
        err = math.dist(rb[:3], list(pose[:3]))
        return {"target": [round(float(v), 2) for v in pose[:3]], "readback": [round(v, 2) for v in rb],
                "err_mm": round(err, 3), "R11": round(float(pose[0]), 2), "R12": round(float(pose[1]), 2),
                "R13": round(float(pose[2]) - self.z_ref, 2), **extra}

    def halt(self):
        try:
            self.robot.halt()
        except Exception:
            pass
