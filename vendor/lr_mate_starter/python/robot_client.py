#!/usr/bin/env python3
"""Talk to the robot (or to fake_robot.py) over its built-in web server.

    from robot_client import Robot
    bot = Robot("127.0.0.1:8080")          # pretend controller
    # bot = Robot("192.168.1.10")          # the real arm. Only Alastair runs this, pendant in hand.
    print(bot.move_to(-175, 300, 100))     # -> "arrived", "rejected:..." or "timeout"

Standard library only. The register writes and the handshake are the ones proven
on the real controller on 1 December 2026.
"""
import re, time, urllib.error, urllib.parse, urllib.request

R_FLAG, R_X, R_Y, R_HEIGHT, R_CUP, R_ANGLE = 10, 11, 12, 13, 14, 15
GO, ARRIVED, REJECTED = 1, 2, 9
CUP_OFF, CUP_GRIP, CUP_LET_GO = 0, 1, 2
READBACK_TOLERANCE = 0.01
_REG = re.compile(r"\[(\d+)\]\s*=\s*(-?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)")
_NUM = r"(-?(?:\d+\.?\d*|\.\d+))"


class RobotLinkError(Exception):
    pass


def touch_task(tasks):
    """TOUCH2's (line, status) in a SHOW TASKS listing, or None when it isn't listed."""
    m = re.search(r"\bTOUCH2?\s+Line:\s*(\d+)\s+Status:\s*(\w+)", tasks, re.IGNORECASE)
    return (int(m.group(1)), m.group(2).upper()) if m else None


class Robot:
    def __init__(self, address="127.0.0.1:8080", timeout_s=30.0, poll_s=0.1):
        self.base = "http://" + address
        self.timeout_s, self.poll_s = timeout_s, poll_s

    def get(self, path, params=None):
        url = self.base + urllib.parse.quote(path)
        if params:
            url += "?" + urllib.parse.urlencode(params)
        try:
            with urllib.request.urlopen(url, timeout=5) as r:
                return r.read().decode("latin-1", "replace")
        except urllib.error.HTTPError as e:
            raise RobotLinkError("the controller answered HTTP %d for %s (401 = KAREL/KCL locked on the pendant, 404 = no such page)" % (e.code, path)) from None
        except Exception as e:
            raise RobotLinkError("cannot reach the controller at %s (%s)" % (self.base, e)) from None

    # ---- registers
    def read_regs(self):
        regs = {int(i): float(v) for i, v in _REG.findall(self.get("/MD/NUMREG.VA"))}
        if not regs:
            raise RobotLinkError("NUMREG.VA came back but no register values could be read from it")
        return regs

    def get_reg(self, index):
        return self.read_regs()[index]

    def set_reg(self, index, value):
        real = isinstance(value, float)
        return self.get("/KAREL/ComSet", {"sValue": ("%.4f" % value) if real else str(int(value)),
                                          "sIndx": int(index), "sRealFlag": 1 if real else -1, "sFc": 2})

    # ---- status (read-only)
    def position(self):
        """Tool position as the robot reports it: dict with x, y, z (mm) and w, p, r (degrees)."""
        txt = self.get("/KCL/show curpos")
        out = {}
        for k in "XYZWPR":
            m = re.search(k + r"\s*:\s*" + _NUM, txt)
            if m:
                out[k.lower()] = float(m.group(1))
        return out

    def touch_running(self):
        return self.touch_line() is not None

    def touch_line(self):
        """The line TOUCH2 is on, or None when it isn't running."""
        task = touch_task(self.get("/KCL/show tasks"))
        return task[0] if task and task[1] == "RUNNING" else None

    def taught_point(self):
        """PR[21] as the robot holds it: dict with x, y, z (mm) and w, p, r (degrees)."""
        txt = self.get("/MD/POSREG.VA")
        at = txt.find("[1,21]")
        if at < 0:
            raise RobotLinkError("PR[21] is not in POSREG.VA")
        out = {}
        for k in "XYZWPR":
            m = re.search(k + r"\s*:\s*" + _NUM, txt[at:])
            if m:
                out[k.lower()] = float(m.group(1))
        return out

    # ---- the move contract
    def move_to(self, x, y, height, cup=CUP_OFF, angle=0.0):
        """Ask TOUCH for one straight-line move. height is mm above the taught point PR[21].
        The cup switches after the arm arrives. Returns "arrived", "rejected:R10=9", "rejected:readback R11" or "timeout".
        "timeout" usually means the robot raised an alarm (for example MOTN-018, out of reach) and paused:
        the request is taken back, and the program stays paused until the alarm is reset at the robot.
        R[10] is cleared to 0 first, so only this request's answer can set it to 2 or 9. Only values the registers
        don't already hold are sent, to 4 decimal places. All, R[10] included, are read back before R[10] is set to 1;
        any that differ by more than 0.01 make the move "rejected:readback" with those registers, without the arm moving."""
        held = self.read_regs()
        if int(round(held[R_FLAG])) == GO:
            raise RobotLinkError("a request is already waiting in R[10]; not sending another")
        sent = {R_FLAG: 0, R_X: float(x), R_Y: float(y), R_HEIGHT: float(height), R_CUP: int(cup), R_ANGLE: float(angle)}
        for index, value in sent.items():
            if index not in held or abs(held[index] - round(value, 4)) > 0.00005:
                self.set_reg(index, value)
        regs = self.read_regs()
        ignored = [i for i, v in sent.items() if i not in regs or abs(regs[i] - v) > READBACK_TOLERANCE]
        if ignored:
            return "rejected:readback " + ",".join(f"R{i}" for i in ignored)   # the controller can ignore a write without an error
        self.set_reg(R_FLAG, GO)                       # always written last
        t = time.time()
        while time.time() - t < self.timeout_s:
            flag = int(round(self.get_reg(R_FLAG)))
            if flag == ARRIVED:
                return "arrived"
            if flag == REJECTED:
                return f"rejected:R10={REJECTED}"
            time.sleep(self.poll_s)
        self.set_reg(R_FLAG, 0)                        # take the request back so it cannot fire later
        return "timeout"
