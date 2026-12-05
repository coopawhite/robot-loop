"""One robot interface, four backends.

Everything above this layer (teleop, policies, the task planner, the
recorder) talks to a Robot and never needs to know which one it is:

  SimRobotRT       MuJoCo cell in real time, in this process
  SocketRobot      TLSRV + TLMOVE over TCP: the real R-30iA, or the
                   virtual controller running the same KAREL and TP code
  WebRegisterRobot the proven TOUCH program over the controller's web
                   server (slow: one discrete move at a time)

Interface
---------
  state() -> dict(t, joints[6] pendant deg, pose[6] cup tip x,y,z,w,p,r,
                  vacuum, moving, error, holding?)
  servo(pose, speed)            stream a target (small steps)
  move_linear(pose, speed)      one move, waits until it arrives
  set_vacuum(on)
  halt()                        stop where it is
  close()
Units: mm, degrees, FANUC WORLD frame, cup tip as the tool (UTOOL 1).
"""
from __future__ import annotations

import re
import socket
import threading
import time
from typing import Optional

import numpy as np

from . import kinematics as K


class RobotError(Exception):
    pass


REFUSALS = {0: "ok", 1: "message format", 2: "outside the limit box", 3: "step too large",
            4: "speed or CNT out of range", 5: "not reachable", 6: "position register write failed"}


# --------------------------------------------------------------------- simulator
class SimRobotRT:
    """Runs a SimRobot in a background thread at real time."""

    kind = "sim"

    def __init__(self, sim, realtime=True, rate=1.0):
        from .sim import ITP
        self.sim = sim
        self.lock = threading.RLock()
        self.realtime = realtime
        self.rate = rate
        self._stop = threading.Event()
        self._itp = ITP
        self._th = threading.Thread(target=self._loop, daemon=True, name="sim-rt")
        self._th.start()

    def _loop(self):
        nxt = time.monotonic()
        while not self._stop.is_set():
            with self.lock:
                self.sim.step(self._itp)
            nxt += self._itp / self.rate
            d = nxt - time.monotonic()
            if d > 0:
                time.sleep(d)
            else:
                nxt = time.monotonic()

    def state(self):
        with self.lock:
            s = self.sim.state()
        return s

    def servo(self, pose, speed=100.0):
        with self.lock:
            ok = self.sim.servo(pose, speed)
        return ok

    def move_linear(self, pose, speed=100.0, timeout=60.0):
        t0 = time.monotonic()
        with self.lock:
            self.sim.ctrl.move_linear(pose, speed)
        while time.monotonic() - t0 < timeout:
            with self.lock:
                if not self.sim.ctrl.moving:
                    err = self.sim.ctrl.error
                    break
            time.sleep(0.01)
        else:
            raise RobotError("move timed out")
        if getattr(self, "_halt_t", 0.0) >= t0:      # halted during this move: the caller must not carry on
            raise RobotError("stopped by operator")
        if err:
            raise RobotError(err)

    def set_vacuum(self, on):
        with self.lock:
            self.sim.set_vacuum(on)

    def halt(self):
        self._halt_t = time.monotonic()
        with self.lock:
            self.sim.stop()

    def parts(self):
        with self.lock:
            return self.sim.parts()

    def close(self):
        self._stop.set()


# --------------------------------------------------------------------- socket link
class SocketRobot:
    """Client for karel/src/tlsrv.kl (real controller or virtual controller)."""

    kind = "socket"

    def __init__(self, host="127.0.0.1", port=59002, timeout=2.0):
        self.host, self.port = host, port
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(timeout)
        self.buf = b""
        self.seq = 0
        self.vacuum = False
        self.last = None
        self.lock = threading.Lock()

    # --- wire format (must match tlsrv.kl)
    @staticmethod
    def _num(v):
        s = f"{abs(v):013.6f}"
        if len(s) > 13:
            raise RobotError(f"value {v} too large for the wire format")
        return ("+" if v >= 0 else "-") + s

    def encode_target(self, kind, pose, speed, cnt, vac):
        self.seq = (self.seq + 1) % 1000000
        fields = ":".join(self._num(float(v)) for v in pose)
        line = f"{kind}:{self.seq:06d}:{fields}:{int(round(speed)):04d}:{int(cnt):03d}:{1 if vac else 0}"
        assert len(line) == 109, len(line)
        return line

    def _readline(self):
        while True:
            for sep in (b"\n", b"\r"):
                i = self.buf.find(sep)
                if i >= 0:
                    line = self.buf[:i]
                    self.buf = self.buf[i + 1:].lstrip(b"\r\n")
                    if line.strip():
                        return line.decode("latin-1")
            data = self.sock.recv(4096)
            if not data:
                raise RobotError("robot closed the connection")
            self.buf += data

    def request(self, line):
        with self.lock:
            self.sock.sendall((line + "\n").encode("latin-1"))
            reply = self._readline()
        self.last = self.parse_reply(reply)
        return self.last

    @staticmethod
    def parse_reply(line):
        parts = [p.strip() for p in line.split(":")]
        if len(parts) < 7:
            raise RobotError(f"bad reply: {line!r}")
        pose = [float(x) for x in parts[3].split(",")]
        joints = [float(x) for x in parts[4].split(",")]
        return {"kind": parts[0], "seq": int(parts[1]), "code": int(parts[2]),
                "reason": REFUSALS.get(int(parts[2]), "?"), "pose": pose, "joints": joints,
                "vacuum": parts[5] == "1", "stream_state": int(parts[6]),
                "t": time.monotonic(), "error": None, "moving": None}

    # --- interface
    def state(self):
        return self.request("S")

    def servo(self, pose, speed=100.0, cnt=100):
        r = self.request(self.encode_target("P", pose, speed, cnt, self.vacuum))
        return r["kind"] == "A"

    def move_linear(self, pose, speed=100.0, timeout=60.0, tol=0.5):
        r = self.request(self.encode_target("M", pose, speed, 0, self.vacuum))
        if r["kind"] != "A":
            raise RobotError(f"move refused: {r['reason']}")
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if getattr(self, "_halt_t", 0.0) >= t0:  # halted during this move: stop waiting, do not carry on
                raise RobotError("stopped by operator")
            s = self.state()
            dp, da = K.pose_distance(s["pose"], pose)
            if dp < tol and da < 0.5:
                return
            time.sleep(0.02)
        raise RobotError("move timed out")

    def set_vacuum(self, on):
        self.vacuum = bool(on)
        self.request(f"V:{1 if on else 0}")

    def halt(self):
        self._halt_t = time.monotonic()
        self.request("H")

    def close(self):
        try:
            self.request("Q")
        except Exception:
            pass
        self.sock.close()


# --------------------------------------------------------------------- web/register link
class WebRegisterRobot:
    """The TOUCH program over the controller's web server (proven 1 Dec 2026).

    TOUCH waits for R[10]=1, moves to PR[21] with X=R[11], Y=R[12],
    Z=PR[21].Z+R[13], keeps PR[21]'s orientation, then sets R[10]=2 (or 9 if
    the target is outside its limits).  Only X, Y and a height can be set.
    """

    kind = "web"

    def __init__(self, host="192.168.1.10", port=80, timeout=3.0):
        import urllib.request
        self.base = f"http://{host}:{port}" if port != 80 else f"http://{host}"
        self.urlopen = urllib.request.urlopen
        self.timeout = timeout

    def _get(self, path):
        with self.urlopen(self.base + path.replace(" ", "%20"), timeout=self.timeout) as r:
            return r.read().decode("latin-1")

    def _write_reg(self, n, v):
        # 5 Dec: skip a target register whose value this link already wrote (each write is one HTTP request;
        # R[10] is the handshake and is always written).  The cache only lives as long as this link object.
        cache = self.__dict__.setdefault("_written", {})
        if n != 10 and cache.get(n) == v:
            return
        real = isinstance(v, float) and not float(v).is_integer()
        # 5 Dec 12:10: a whole-number float went out as "100.0" with the integer flag and the real controller
        # ignored it (R[13] stayed at the last run's 106.4).  Whole numbers are sent as plain integers.
        sv = v if real else int(v)
        self._get(f"/karel/ComSet?sValue={sv}&sIndx={n}&sRealFlag={1 if real else -1}&sFc=2")
        if n != 10:
            cache[n] = v

    def _regs(self):
        txt = self._get("/MD/NUMREG.VA")
        out = {}
        for m in re.finditer(r"\[(\d+)\]\s*=\s*(-?[\d.]+)", txt):
            out[int(m.group(1))] = float(m.group(2))
        return out

    def state(self):
        txt = self._get("/KCL/show curpos")
        vals = dict(re.findall(r"([XYZWPR]):\s*(-?[\d.]+)", txt))
        pose = [float(vals.get(k, "nan")) for k in "XYZWPR"]
        return {"t": time.monotonic(), "pose": pose, "joints": None, "vacuum": None,
                "moving": None, "error": None}

    def servo(self, pose, speed=None):
        raise RobotError("the web/register link cannot stream; use move_linear")

    def move_linear(self, pose, speed=None, timeout=60.0, z_ref=None):
        if z_ref is None:
            raise RobotError("pass z_ref = PR[21] Z so the height can be set as R[13]")
        # Clear R[10] first and confirm it below: a stale 2 or 9 from the last move must never be read as this
        # move's answer (if the GO write were dropped, the first poll would see the old 2 and report arrival).
        self._write_reg(10, 0)
        self._write_reg(11, float(pose[0]))
        self._write_reg(12, float(pose[1]))
        self._write_reg(13, float(pose[2]) - float(z_ref))
        # Read the target back BEFORE asking for the move: the arm goes wherever R[11..13] say, not where we meant.
        want = {10: 0.0, 11: float(pose[0]), 12: float(pose[1]), 13: float(pose[2]) - float(z_ref)}
        want.update(getattr(self, "_expect_extra", None) or {})        # TOUCH2: R[14] cup, R[15] wrist angle
        got = self._regs()
        bad = {n: (w, got.get(n)) for n, w in want.items() if got.get(n) is None or abs(got[n] - w) > 0.02}
        if bad:
            self.__dict__.pop("_written", None)
            raise RobotError("the robot's target registers do not match what was sent, so no move was requested: "
                             + ", ".join(f"R[{n}] is {g} (sent {w:.3f})" for n, (w, g) in sorted(bad.items())))
        self._write_reg(10, 1)
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            r10 = self._regs().get(10)
            if r10 == 2:
                return
            if r10 == 9:
                raise RobotError("TOUCH refused the target (outside its limits)")
            time.sleep(0.04)
        self._write_reg(10, 0)
        raise RobotError("TOUCH did not answer in time (is it running? step mode off?)")

    def set_vacuum(self, on):
        raise RobotError("the TOUCH program has no vacuum output yet")

    def halt(self):
        self._write_reg(10, 0)

    def close(self):
        pass


def connect(spec: str, sim_factory=None):
    """'sim' | 'vc' (start a virtual controller) | 'tcp://host:port' | 'web://host'."""
    if spec == "sim":
        if sim_factory is None:
            from .sim import SimRobot
            sim = SimRobot()
        else:
            sim = sim_factory()
        return SimRobotRT(sim)
    if spec.startswith("tcp://"):
        host, _, port = spec[6:].partition(":")
        return SocketRobot(host, int(port or 59002))
    if spec.startswith("web://"):
        host, _, port = spec[6:].partition(":")
        return WebRegisterRobot(host, int(port or 80))
    raise ValueError(f"unknown robot spec {spec!r}")
