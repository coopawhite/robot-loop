"""The in-process tap: every run that opens the cameras records its own camera streams, without changing what
the run sees.

realcam/cameras.py FrameReader asks sink_for(role) once per camera.  With the tap off (the default) that is
None and FrameReader behaves exactly as before.  With it on (capture/config.json "tap.enabled": true, or the
environment variable CAPTURE_TAP=1), the first camera opened in a process starts ONE session for that process,
runs/capture/<stamp>_tap-<command>/ (e.g. tap-realarm-run, tap-realarm-practice, tap-realcam-find), and the
grab loop hands every Nth grab (video fps, stills, snapshots) to the session's writer threads.  The session is
closed when the process exits (atexit); video is cut into segments so a window closed mid-run loses at most
the last segment.

Switch:  python -m capture tap on | off | status   (scripts\\CAPTURE_TAP_ON.bat / CAPTURE_TAP_OFF.bat)
"""
from __future__ import annotations

import atexit
import os
import sys
import threading
from typing import Optional

from . import settings as S

_lock = threading.Lock()
_session = None
_failed: Optional[str] = None


def enabled() -> bool:
    env = os.environ.get("CAPTURE_TAP", "").strip().lower()
    if env in ("1", "on", "true", "yes"):
        return True
    if env in ("0", "off", "false", "no"):
        return False
    return bool(S.load()["tap"].get("enabled", False))


def command_label(argv=None) -> str:
    """'tap-realarm-run' from python -m realarm run ...; 'tap-run_picks' from tools/run_picks.py."""
    argv = list(sys.argv if argv is None else argv)
    if not argv:
        return "tap"
    a0 = argv[0] or ""
    base = os.path.basename(a0)
    prog = os.path.basename(os.path.dirname(a0)) if base == "__main__.py" else os.path.splitext(base)[0]
    sub = next((x for x in argv[1:] if x and not x.startswith("-")), "")
    sub = os.path.splitext(os.path.basename(sub))[0] if (os.sep in sub or "/" in sub or sub.endswith(".json")) else sub
    return S.safe("tap-" + "-".join(p for p in (prog, sub) if p))


def session():
    """This process's tap session (made on first use), or None if the tap is off or could not start."""
    global _session, _failed
    if not enabled() or _failed:
        return None
    with _lock:
        if _session is None:
            try:
                from .session import Session
                tc = S.load()["tap"]
                _session = Session(command_label(), mode="tap", robot=bool(tc.get("robot", True)),
                                   robot_hz=tc.get("robot_hz"), regs_every=tc.get("regs_every"),
                                   screens=bool(tc.get("screens", True)))
                atexit.register(close)
                print(f"[capture] tap recording this run's cameras -> {_session.folder}", flush=True)
            except Exception as e:                    # noqa: BLE001 -- recording never stops a run
                _failed = f"{type(e).__name__}: {e}"
                print(f"[capture] tap could not start ({_failed}); the run carries on without recording", flush=True)
                return None
        return _session


def sink_for(role: str):
    s = session()
    return None if s is None else s.sink(role)


def close():
    global _session
    with _lock:
        s, _session = _session, None
    if s is not None:
        try:
            m = s.close()
            n = sum(c.get("video_frames", 0) for c in m.get("cameras", {}).values())
            d = sum(c.get("dropped", 0) for c in m.get("cameras", {}).values())
            print(f"[capture] tap saved {s.folder}  ({n} video frames, {d} dropped)", flush=True)
        except Exception as e:                        # noqa: BLE001
            print(f"[capture] tap close: {type(e).__name__}: {e}", flush=True)


def _reset_for_tests():
    global _session, _failed
    close()
    _failed = None
