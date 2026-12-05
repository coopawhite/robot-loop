"""Issue #21: record the arm's position for the answers.  READ ONLY: it reads /KCL/show curpos and never writes
to the robot.  Every result goes to issue21/session.json (and the lines printed go to issue21/last.txt).

  record.py spot stack|free1|free2|free3|free4      section 6: cup tip touching the sheet at the spot's centre
  record.py brick <shot> <kind> <level> [--n N]     section 7: cup on the centre of the brick's top
  record.py hover300                                section 2: cup about 300 mm above the sheet, asks one y/n
  record.py suction yellow_2x4|khaki_tall_2x4       section 5: short guided y/n and number prompts
  record.py same <from_shot> <to_shot>              copy bricks already recorded (towers: the lower bricks are
                                                    covered by the time the bigger tower is shot)
  record.py show                                    what is recorded and what is still missing

--pose=x,y,z,w,p,r  use this instead of reading the controller (tests); give it more than once for a sequence.
                    (write it with '=': a value starting with '-' is otherwise taken for an option)
--answers y,n,10    answers for the prompts instead of the keyboard (tests).
Exit 0 = saved, 2 = saved with a warning, 1 = nothing saved.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import i21common as C  # noqa: E402

SPOTS = ("stack", "free1", "free2", "free3", "free4")
KIND_ALIASES = {"yellow": "yellow_2x4", "khaki": "khaki_tall_2x4"}


class Stop(Exception):
    pass


class Out:
    def __init__(self):
        self.lines = []

    def __call__(self, s=""):
        print(s, flush=True)
        self.lines.append(s)


class Asker:
    def __init__(self, answers, out):
        self.q = None if answers is None else [a.strip() for a in answers.split(",")]
        self.out = out

    def _raw(self, prompt, one_key):
        if self.q is not None:
            if not self.q:
                raise Stop("ran out of --answers")
            a = self.q.pop(0)
            print(f"{prompt}{a}")
            return a
        if one_key and os.name == "nt" and sys.stdin.isatty():
            import msvcrt
            print(prompt, end="", flush=True)
            ch = msvcrt.getwch()
            print(ch)
            return ch
        return input(prompt)

    def yn(self, prompt) -> bool:
        while True:
            a = self._raw(prompt + " (y/n) ", True).strip().lower()
            if a in ("q",):
                raise Stop("stopped, nothing saved")
            if a in ("y", "n"):
                self.out.lines.append(f"{prompt} {a}")
                return a == "y"

    def num(self, prompt, blank_ok=False):
        while True:
            a = self._raw(prompt + " ", False).strip().lower()
            if a == "q":
                raise Stop("stopped, nothing saved")
            if a == "" and blank_ok:
                self.out.lines.append(f"{prompt} (none)")
                return None
            try:
                v = float(a)
            except ValueError:
                if self.q is not None:
                    raise Stop(f"not a number: {a!r}")
                print("  type a number, then Enter")
                continue
            self.out.lines.append(f"{prompt} {v:g}")
            return v

    def key(self, prompt):
        a = self._raw(prompt + " ", True).strip().lower()
        if a == "q":
            raise Stop("stopped, nothing saved")


def fmt(v, nd=1):
    return None if v is None else round(float(v), nd)


def pose_checks(pose, cfg, expect_height, what):
    """Warnings for a touch: height off, cup tilted, outside the boxes."""
    x, y, z, w, p, r = pose
    warn = []
    h = z - C.sheet_z(cfg)
    off = h - expect_height
    if abs(off) > cfg["z_tol_mm"]:
        warn.append(f"cup is {abs(off):.1f} mm {'above' if off > 0 else 'below'} {what}")
    t = C.tilt_deg(w, p)
    if t > cfg["tilt_tol_deg"]:
        warn.append(f"cup tilted {t:.1f} deg (W {w:.1f} P {p:.1f}): X/Y are the flange's, not the cup tip's")
    if not C.in_box(x, y, cfg["touch2_box"]):
        warn.append("outside TOUCH2's box (X -510..160, Y 150..745)")
    elif not C.in_box(x, y, cfg["repo_box"]):
        warn.append("outside the repo's old box (X -505..105, Y 185..695)")
    return h, warn


def record_entry(pose, cfg, h, warn):
    x, y, z, w, p, r = pose
    return {"x": fmt(x), "y": fmt(y), "z": fmt(z, 2), "w": fmt(w, 2), "p": fmt(p, 2), "r": fmt(C.norm_r(r, cfg), 3),
            "r_raw": fmt(r, 3), "angle": fmt(C.brick_angle(r, cfg), 2), "height_mm": fmt(h, 2),
            "t": C.stamp(), "warnings": warn}


def cmd_spot(a, cfg, ses, src, out, ask):
    if a.name not in SPOTS:
        raise Stop(f"spot must be one of {', '.join(SPOTS)}")
    pose = src.read()
    h, warn = pose_checks(pose, cfg, 0.0, "the sheet (it should touch)")
    e = record_entry(pose, cfg, h, warn)
    for other, o in ses["spots"].items():
        if other == a.name:
            continue
        g = C.brick_gap(e, o, cfg)
        if g < cfg["min_edge_gap_mm"]:
            warn.append(f"only {g:.0f} mm between brick edges at {a.name} and {other} (needs {cfg['min_edge_gap_mm']:.0f})")
    ses["spots"][a.name] = e
    out(f"{a.name} saved: X {e['x']}  Y {e['y']}  R {e['r']}")
    return warn


def cmd_brick(a, cfg, ses, src, out, ask):
    shots = cfg["shots"]
    kind = KIND_ALIASES.get(a.kind, a.kind)
    if a.shot not in shots:
        raise Stop(f"unknown shot {a.shot!r}")
    if kind not in cfg["kinds"]:
        raise Stop(f"unknown kind {a.kind!r}")
    slots = shots[a.shot]
    if not slots:
        raise Stop(f"shot {a.shot} has no bricks")
    rec = ses["bricks"].setdefault(a.shot, {})
    n = a.n
    if n is None:
        free = [i + 1 for i, (k, lv) in enumerate(slots) if k == kind and lv == a.level and str(i + 1) not in rec]
        if not free:
            raise Stop(f"{a.shot} has no free slot for a {kind} at level {a.level} (use --n to re-record one)")
        n = free[0]
    if not 1 <= n <= len(slots):
        raise Stop(f"{a.shot} has bricks 1..{len(slots)}")
    warn = []
    if list(slots[n - 1]) != [kind, a.level]:
        warn.append(f"config says brick {n} of {a.shot} is {slots[n - 1][0]} at level {slots[n - 1][1]}")
    below_recs = sorted((v for k, v in rec.items() if k != str(n) and v["level"] < a.level), key=lambda v: v["level"])
    below = [v["kind"] for v in below_recs] if [v["level"] for v in below_recs] == list(range(a.level)) else None
    top = C.expected_top(kind, a.level, cfg, below)
    pose = src.read()
    h, w2 = pose_checks(pose, cfg, top, f"the top of a {kind} at level {a.level} ({top:.1f} mm)")
    warn += w2
    e = record_entry(pose, cfg, h, warn)
    e.update({"kind": kind, "level": a.level, "expected_top_mm": top})
    if a.level > 0:
        under = [v for v in below_recs if v["level"] == a.level - 1]
        if under:
            d = math.hypot(e["x"] - under[0]["x"], e["y"] - under[0]["y"])
            if d > 10.0:
                warn.append(f"{d:.0f} mm off the centre of the brick below")
    rec[str(n)] = e
    out(f"{a.shot} brick {n} ({kind}, level {a.level}) saved: X {e['x']}  Y {e['y']}  R {e['r']}")
    return warn


def cmd_hover(a, cfg, ses, src, out, ask):
    pose = src.read()
    h = pose[2] - C.sheet_z(cfg)
    warn = []
    if abs(h - cfg["hover_target_mm"]) > cfg["hover_tol_mm"]:
        warn.append(f"cup is {h:.0f} mm above the sheet, not about {cfg['hover_target_mm']:.0f}")
    out(f"Cup is {h:.0f} mm above the sheet at X {pose[0]:.0f} Y {pose[1]:.0f}.")
    clear = ask.yn("Does the cup clear both cameras and the light frame?")
    ses["hover300"] = {"height_mm": fmt(h, 1), "x": fmt(pose[0]), "y": fmt(pose[1]), "z": fmt(pose[2], 2),
                       "clear": clear, "t": C.stamp(), "warnings": warn}
    out(f"hover saved: {h:.0f} mm, clears {'yes' if clear else 'NO'}")
    return warn


def _seat_press(ask, src, out):
    """(seats, press mm, how it was measured).  Reads the position at first touch and when seated if it can."""
    ask.key("Seat test: cup on the top brick at FIRST touch, then press any key.")
    try:
        z1 = src.read()[2]
    except Exception:                      # noqa: BLE001 -- no position: he types the number instead
        z1 = None
    seats = ask.yn("Jog down 1 mm at a time. Did the studs seat?")
    if not seats:
        return False, None, "did not seat"
    if z1 is not None:
        try:
            z2 = src.read()[2]
            return True, round(z1 - z2, 1), {"z_first_touch": round(z1, 2), "z_seated": round(z2, 2)}
        except Exception:                  # noqa: BLE001
            pass
    return True, ask.num("How many mm past first touch did they seat?"), "typed"


def cmd_suction(a, cfg, ses, src, out, ask):
    kind = KIND_ALIASES.get(a.kind, a.kind)
    if kind not in cfg["kinds"]:
        raise Stop(f"unknown kind {a.kind!r}")
    out(f"Suction test, {kind}.  q stops without saving.")
    lifts = ask.yn("Cup centred, suction on, lift 100 mm: does it lift?")
    holds = ask.yn("Fastest move you are happy with: does it hold?") if lifts else False
    long_mm = ask.num("Largest offset ALONG the long side that holds (0/5/10/15/20 mm)?") if lifts else None
    across_mm = ask.num("Largest offset ACROSS that holds (0/5/10 mm)?") if lifts else None
    seats, press, how = _seat_press(ask, src, out)
    mass = ask.num("Mass in grams (Enter = no scale)?", blank_ok=True)
    warn = []
    if press is not None and not 0 <= press <= 30:
        warn.append(f"seat press {press} mm looks wrong (expected 0..30)")
    if long_mm is not None and long_mm not in (0, 5, 10, 15, 20):
        warn.append(f"long offset {long_mm:g} is not one of the tested steps")
    if across_mm is not None and across_mm not in (0, 5, 10):
        warn.append(f"across offset {across_mm:g} is not one of the tested steps")
    ses["suction"][kind] = {"lifts": lifts, "holds_fast_move": holds, "cup_room_long_mm": long_mm,
                            "cup_room_across_mm": across_mm, "seat_press_mm": press, "seats": seats,
                            "mass_g": mass, "seat_measured": how, "t": C.stamp(), "warnings": warn}
    out(f"{kind} saved: lifts {lifts}, holds {holds}, room {long_mm}/{across_mm} mm, seat {press} mm")
    return warn


def cmd_same(a, cfg, ses, src, out, ask):
    shots = cfg["shots"]
    for s in (a.src, a.dst):
        if s not in shots:
            raise Stop(f"unknown shot {s!r}")
    have = ses["bricks"].get(a.src, {})
    if not have:
        raise Stop(f"nothing recorded for {a.src} yet")
    dst = ses["bricks"].setdefault(a.dst, {})
    copied = []
    for n, e in sorted(have.items(), key=lambda kv: int(kv[0])):
        for i, (kind, level) in enumerate(shots[a.dst], 1):
            if str(i) not in dst and kind == e["kind"] and level == e["level"]:
                dst[str(i)] = dict(e, copied_from=f"{a.src} brick {n}")
                copied.append(str(i))
                break
    if not copied:
        raise Stop(f"no empty matching slot in {a.dst}")
    out(f"{a.dst}: bricks {', '.join(copied)} copied from {a.src}")
    return []


def cmd_show(a, cfg, ses, src, out, ask):
    missing = [s for s in SPOTS if s not in ses["spots"]]
    out("spots missing: " + (", ".join(missing) or "none"))
    todo = []
    for shot, slots in cfg["shots"].items():
        have = ses["bricks"].get(shot, {})
        miss = [str(i + 1) for i in range(len(slots)) if str(i + 1) not in have]
        if miss:
            todo.append(f"{shot}:{'/'.join(miss)}")
    out("bricks missing: " + (", ".join(todo) or "none"))
    out("hover300: " + ("not done" if not ses["hover300"] else f"{ses['hover300']['height_mm']} mm, clear {ses['hover300']['clear']}"))
    out("suction done: " + (", ".join(ses["suction"]) or "none"))
    return []


def main(argv=None):
    def common(p, default):
        kw = {} if default else {"default": argparse.SUPPRESS}
        p.add_argument("--pose", action="append", help="x,y,z,w,p,r instead of reading the controller (tests)", **kw)
        p.add_argument("--answers", help="comma-separated answers for the prompts (tests)", **kw)
        p.add_argument("--session", help="session file (default issue21/session.json)", **kw)
        p.add_argument("--config", help="config file (default issue21/config.json)", **kw)
        p.add_argument("--host", help="controller address (default from config.json)", **kw)

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    common(ap, True)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("spot")
    p.add_argument("name")
    p = sub.add_parser("brick")
    p.add_argument("shot")
    p.add_argument("kind")
    p.add_argument("level", type=int)
    p.add_argument("--n", type=int)
    sub.add_parser("hover300")
    p = sub.add_parser("suction")
    p.add_argument("kind")
    p = sub.add_parser("same")
    p.add_argument("src")
    p.add_argument("dst")
    sub.add_parser("show")
    for sp in sub.choices.values():
        common(sp, False)
    try:
        a = ap.parse_args(argv)
    except SystemExit as e:                # a usage error is "nothing saved" (1), never "saved with a warning" (2)
        return 0 if e.code in (0, None) else 1

    cfg = C.load_config(a.config)
    out = Out()
    ask = Asker(a.answers, out)
    src = C.PoseSource(a.pose, a.host or cfg["host"])
    fn = {"spot": cmd_spot, "brick": cmd_brick, "hover300": cmd_hover, "suction": cmd_suction, "same": cmd_same,
          "show": cmd_show}[a.cmd]
    last = Path(a.session).with_name("last.txt") if a.session else C.LAST
    try:
        ses = C.load_session(a.session)
        warn = fn(a, cfg, ses, src, out, ask)
        if a.cmd != "show":
            ses["log"].append({"t": C.stamp(), "cmd": " ".join(sys.argv[1:] if argv is None else argv),
                               "fake_pose": src.fake, "warnings": warn})
            C.save_session(ses, a.session)
        if warn:
            out("CHECK: " + "; ".join(warn))
        rc = 2 if warn else 0
    except Stop as e:
        out(f"Not saved: {e}")
        rc = 1
    except Exception as e:                 # noqa: BLE001 -- one plain line for the window, nothing saved
        out(f"Not saved: {type(e).__name__}: {e}")
        rc = 1
    try:
        last.write_text("\n".join(out.lines) + f"\nexit {rc}\n", encoding="utf-8")
    except OSError:
        pass
    return rc


if __name__ == "__main__":
    sys.exit(main())
