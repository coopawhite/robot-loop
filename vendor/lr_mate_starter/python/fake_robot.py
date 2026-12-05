#!/usr/bin/env python3
"""A pretend FANUC controller for practising the robot link with no robot.

It answers the same web addresses the real R-30iA Mate does and runs the same
logic as the TOUCH pendant program, so code written against it should work on
the real arm by changing only the address.

    python fake_robot.py                 (listens on http://127.0.0.1:8080)
    python fake_robot.py --port 8080 --speed 5

Standard library only. Page layouts are simplified copies of the real ones:
the client in robot_client.py reads both. It serves the registers, the position
register PR[21], the tool position, the task list, the active alarm, reset, and
four status variables. Other addresses on the real controller answer 404 here.
Like the real one, it ignores without an error a ComSet whose value has a decimal
point while sRealFlag is -1, and it keeps reals to single precision.

Its limit box and taught point suit the simulator's layout. The numbers on the
real robot are different and are set by Alastair on the pendant.
"""
import argparse, math, re, struct, threading, time, urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# The limit box the robot program checks (mm). Alastair sets the real numbers on the pendant.
LIMITS = {"x": (-505, 105), "y": (185, 695), "h": (0, 300), "angle": (-90, 90)}
PR21 = {"x": -189.485, "y": 473.568, "z": -325.0, "w": 180.0, "p": 0.0, "r": 0.0}   # taught point: cup tip on the sheet
TOOL_BELOW_FLANGE = 245.0     # cup lip below the flange face, mm
MOVE_SPEED = 100.0            # mm/s, as in the motion line of TOUCH

A2, LF = 400.0, math.hypot(75.0, 410.0)


def reachable(x, y, z):
    """Can the arm put the cup lip here with the tool pointing straight down?"""
    wz = z + TOOL_BELOW_FLANGE + 80.0
    d = math.hypot(math.hypot(x, y) - 75.0, wz)
    return abs(A2 - LF) < d < A2 + LF


class Controller:
    def __init__(self, speed=1.0):
        self.lock = threading.Lock()
        self.reg = {i: 0.0 for i in range(1, 201)}
        self.pos = dict(PR21, z=PR21["z"] + 100.0)
        self.valve = 0
        self.alarm = ""
        self.speed = speed
        self.dropped = set()        # (register, value or None for any) ComSet writes to ignore, set through /sim/drop by tests
        threading.Thread(target=self._touch, daemon=True).start()

    def _touch(self):                       # the TOUCH program
        while True:
            time.sleep(0.02)
            with self.lock:
                if self.alarm or int(round(self.reg[10])) != 1:      # a paused program does nothing until it is reset
                    continue
                x, y, h, valve, ang = self.reg[11], self.reg[12], self.reg[13], int(round(self.reg[14])), self.reg[15]
            ok = (LIMITS["x"][0] <= x <= LIMITS["x"][1] and LIMITS["y"][0] <= y <= LIMITS["y"][1]
                  and LIMITS["h"][0] <= h <= LIMITS["h"][1] and LIMITS["angle"][0] <= ang <= LIMITS["angle"][1])
            if not ok:
                with self.lock:
                    self.reg[10] = 9.0
                continue
            z = PR21["z"] + h
            if not reachable(x, y, z):
                with self.lock:
                    self.alarm = "MOTN-018 Position not reachable"   # the real task pauses here, R[10] still 1, until someone resets it
                continue
            dist = math.dist((x, y, z), (self.pos["x"], self.pos["y"], self.pos["z"]))
            time.sleep(dist / MOVE_SPEED / self.speed)
            with self.lock:
                self.pos.update(x=x, y=y, z=z, r=PR21["r"] + ang)
                self.valve = valve          # the valve switches after the move arrives
                self.reg[10] = 2.0

    def numreg(self):
        with self.lock:
            lines = ["[*NUMREG*]$NREG_NUM  Storage: CMOS  Access: RW  : ARRAY[200] OF Numeric Reg"]
            for i in sorted(self.reg):
                v = self.reg[i]
                lines.append("  [%d] = %s  ''" % (i, ("%d" % v) if float(v).is_integer() else ("%f" % v)))
        return "\n".join(lines)

    def posreg(self):
        p = PR21
        return ("[*POSREG*]$POSREG  Storage: CMOS  Access: RW  : ARRAY[1,100] OF Position Reg\n"
                "  [1,21] = ''\n  Group: 1   Config: N U T, 0, 0, 0\n"
                "  X: %9.3f   Y: %9.3f   Z: %9.3f\n  W: %9.3f   P: %9.3f   R: %9.3f\n" % (p["x"], p["y"], p["z"], p["w"], p["p"], p["r"]))

    def curpos(self):
        with self.lock:
            p = dict(self.pos)
        return ("Group #: 1\nCURPOS:\nFrame = 0  Tool = 1\n"
                "X:  %9.3f   Y:  %9.3f   Z:  %9.3f\nW:  %9.3f   P:  %9.3f   R:  %9.3f\n"
                % (p["x"], p["y"], p["z"], p["w"], p["p"], p["r"]))


class Handler(BaseHTTPRequestHandler):
    ctl = None

    def log_message(self, *a):
        pass

    def _send(self, body, code=200):
        data = ("<html><body><PRE>\n" + body + "\n</PRE></body></html>").encode("latin-1")
        self.send_response(code)
        self.send_header("Content-Type", "text/html")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        u = urllib.parse.urlparse(self.path)
        path, q = urllib.parse.unquote(u.path).lower(), urllib.parse.parse_qs(u.query)
        c = self.ctl
        if path == "/md/numreg.va":
            return self._send(c.numreg())
        if path == "/karel/comset":
            try:
                idx, text, real = int(q["sIndx"][0]), q["sValue"][0], int(q.get("sRealFlag", ["1"])[0]) == 1
                val = float(text)
                assert int(q["sFc"][0]) == 2 and idx in c.reg
            except Exception:
                return self._send("ComSet: bad request", 400)
            if "." in text and not real:            # the real controller answers as usual and leaves the register as it was
                return self._send("ComSet done")
            with c.lock:
                if (idx, None) not in c.dropped and (idx, val) not in c.dropped:
                    c.reg[idx] = struct.unpack("f", struct.pack("f", val))[0] if real else val
            return self._send("ComSet done")
        if path == "/kcl/show curpos":
            return self._send(c.curpos())
        if path == "/kcl/show tasks":
            return self._send("TOUCH Line: 3 Status:%s" % ("PAUSED" if c.alarm else "RUNNING"))
        if path == "/kcldo/reset":
            with c.lock:
                c.alarm = ""
                if int(round(c.reg[10])) == 1:
                    c.reg[10] = 0.0
            return self._send("reset")
        if path == "/md/posreg.va":
            return self._send(c.posreg())
        if path.startswith("/kcl/show var "):
            name = path[len("/kcl/show var "):].strip().upper()
            fixed = {"$MCR.$GENOVERRIDE": "10", "$SSR.$SINGLESTEP": "0", "$MNUFRAMENUM[1]": "0", "$MNUTOOLNUM[1]": "1"}
            if name in fixed:
                return self._send("%s = %s" % (name, fixed[name]))
        if path == "/md/erract.ls":
            return self._send(c.alarm)
        if path == "/sim/drop":                       # not on the real robot: ignore later writes to sIndx (of sValue only, if given)
            value = float(q["sValue"][0]) if "sValue" in q else None
            with c.lock:
                c.dropped = {(int(i), value) for i in q.get("sIndx", [])}
            return self._send("dropping %s" % sorted(c.dropped))
        if path == "/sim/state":                      # not on the real robot: handy for tests
            with c.lock:
                return self._send(repr({"pos": c.pos, "valve": c.valve, "alarm": c.alarm}))
        return self._send("not found", 404)


def serve(port=8080, speed=1.0):
    Handler.ctl = Controller(speed)
    srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--speed", type=float, default=1.0, help="2 = twice as fast as the real arm at 100 mm/s")
    a = ap.parse_args()
    serve(a.port, a.speed)
    print("Pretend controller on http://127.0.0.1:%d  (Ctrl+C to stop)" % a.port)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
