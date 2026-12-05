"""python -m capture <command>     (cameras + READ-ONLY robot pose + screen grabs; never moves the arm)

  record [--label L] [--roles A,B,wrist] [--minutes 240] [--no-robot] [--no-screens]
                              record until STOP (scripts\\CAPTURE_STOP.bat), Ctrl+C, time limit or low disk
  stop                        ask a running recorder to stop (makes runs\\capture\\STOP)
  snap [label]                snapshot now: full-res picture per camera + screen + robot pose
  tap on | off | status       in-run recording (every realarm run / practice / realcam find records itself)
  pack [--today | --date YYYYMMDD | SESSION ...] [--no-video] [--all-realarm] [--out FILE]
                              one zip with index.html; prints its path and size
  status                      settings, active recorders, disk free, codec that works here
"""
from __future__ import annotations

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if os.path.dirname(HERE) not in sys.path:
    sys.path.insert(0, os.path.dirname(HERE))

from . import settings as S  # noqa: E402


def cmd_record(a):
    from .record import run_record
    run_record(a.label, a.roles.split(",") if a.roles else None, a.minutes, robot=not a.no_robot,
               screens=not a.no_screens)
    return 0


def cmd_stop(a):
    from .record import request_stop
    from .session import active_sessions
    p = request_stop()
    act = [x for x in active_sessions() if x.get("mode") == "record"]
    print(f"STOP written: {p}")
    print("recorder(s) will stop within a second: " + ", ".join(os.path.basename(x["session"]) for x in act)
          if act else "no recorder is running right now (the STOP file is cleared when the next one starts)")
    return 0


def cmd_snap(a):
    from .record import snap
    snap(a.label or "snap")
    return 0


def cmd_tap(a):
    from . import tap
    if a.what in ("on", "off"):
        p = S.save_tap_enabled(a.what == "on")
        print(f"tap {'ON' if a.what == 'on' else 'OFF'} ({p}).  "
              + ("Every realarm run --servo / realarm practice / realcam find from now on records into runs\\capture\\."
                 if a.what == "on" else "Runs no longer record their cameras."))
    env = os.environ.get("CAPTURE_TAP")
    print(f"tap is {'ON' if tap.enabled() else 'OFF'}" + (f" (CAPTURE_TAP={env} overrides the file)" if env else ""))
    return 0


def cmd_pack(a):
    from .pack import collect, pack
    items = collect(a.date, a.sessions or None, video=not a.no_video, all_realarm=a.all_realarm)
    if not a.sessions and not a.today and not a.date:
        print("(no session given: packing today's data)")
    r = pack(items, a.out)
    print(f"ZIP: {r['zip']}")
    print(f"size: {r['bytes'] / 1e6:.1f} MB, {r['files']} files (+ index.html, INDEX.md, pack.json)")
    return 0


def cmd_status(a):
    from . import tap
    from .session import active_sessions, probe_codec
    cfg = S.load()
    root = S.capture_root()
    print("settings:", S.config_path())
    print("tap:", "ON" if tap.enabled() else "OFF")
    print("sessions folder:", root, f"({S.free_gb(root):.1f} GB free)")
    print("codec that writes and reads back here:", "".join(probe_codec(root, cfg["video"]["codecs"])) or "NONE (stills only)")
    try:
        from PIL import ImageGrab  # noqa: F401
        print("screen grabs: Pillow present")
    except Exception as e:                            # noqa: BLE001
        print("screen grabs: OFF (", e, ")")
    act = active_sessions()
    print("recording now:", json.dumps(act, indent=1) if act else "nothing")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m capture", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("record")
    p.add_argument("--label", default="rec")
    p.add_argument("--roles", default=None)
    p.add_argument("--minutes", type=float, default=None)
    p.add_argument("--no-robot", action="store_true")
    p.add_argument("--no-screens", action="store_true")
    p.set_defaults(fn=cmd_record)
    sp.add_parser("stop").set_defaults(fn=cmd_stop)
    p = sp.add_parser("snap")
    p.add_argument("label", nargs="?", default="snap")
    p.set_defaults(fn=cmd_snap)
    p = sp.add_parser("tap")
    p.add_argument("what", choices=["on", "off", "status"])
    p.set_defaults(fn=cmd_tap)
    p = sp.add_parser("pack")
    p.add_argument("sessions", nargs="*")
    p.add_argument("--today", action="store_true")
    p.add_argument("--date", default=None)
    p.add_argument("--no-video", action="store_true")
    p.add_argument("--all-realarm", action="store_true")
    p.add_argument("--out", default=None)
    p.set_defaults(fn=cmd_pack)
    sp.add_parser("status").set_defaults(fn=cmd_status)
    a = ap.parse_args(argv)
    return a.fn(a)


if __name__ == "__main__":
    sys.exit(main())
