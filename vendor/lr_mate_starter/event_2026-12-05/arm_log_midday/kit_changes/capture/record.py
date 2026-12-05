"""Between runs: a recorder that owns the cameras (no preview window), and one-shot snapshots.

    python -m capture record [--label demo] [--roles A,B,wrist] [--minutes 240] [--no-robot] [--no-screens]
    python -m capture stop                  (or double-click scripts\\CAPTURE_STOP.bat: makes runs\\capture\\STOP)
    python -m capture snap [label]          asks a running recorder / tapped run, else takes one itself

The recorder stops cleanly on the STOP file, Ctrl+C, the time limit, or when the disk gets low, and always
closes its video segments, indexes and manifest.  Cameras: realcam.cameras.open_role (cams.json) read by
realcam.cameras.FrameReader (the stale-frame-safe reader) with this session's sinks as its tap.
"""
from __future__ import annotations

import os
import time
from typing import Callable, Dict, Optional

from . import settings as S
from .session import Session, active_sessions


def _open_cameras(roles, opener: Optional[Callable] = None, say=print) -> Dict[str, object]:
    """{role: cap} for the roles that open; a role that fails is reported and left out."""
    caps = {}
    if opener is None:
        from realcam.cameras import cams_cfg, open_role
        cfg = cams_cfg()

        def opener(r):
            if r not in cfg:
                raise SystemExit(f"camera {r} not in realcam/cams.json")
            cap, info = open_role(r, cfg)
            say(f"  {r}: index {info.get('index')} {info.get('size')} {info.get('fourcc')}")
            return cap
    for r in roles:
        try:
            c = opener(r)
        except SystemExit as e:
            say(f"  {r}: not opened ({e})")
            continue
        except Exception as e:                        # noqa: BLE001
            say(f"  {r}: not opened ({type(e).__name__}: {e})")
            continue
        if c is not None:
            caps[r] = c
    return caps


def _close_cameras(readers, caps):
    for r, rd in readers.items():
        ended = rd.stop()
        if ended:
            try:
                caps[r].release()
            except Exception:                         # noqa: BLE001
                pass


def run_record(label: str = "rec", roles=None, minutes: Optional[float] = None, robot: bool = True,
               screens: bool = True, opener: Optional[Callable] = None, cfg: Optional[dict] = None,
               say=print, **session_kw) -> dict:
    """Record until STOP / Ctrl+C / time limit / low disk.  Returns the closed session's manifest."""
    from realcam.cameras import FrameReader
    cfg = cfg or S.load()
    rc = cfg["record"]
    roles = list(roles or rc["roles"])
    limit_s = 60.0 * float(rc["max_minutes"] if minutes is None else minutes)
    min_free = float(rc["min_free_gb"])
    stop = S.stop_file()
    if os.path.exists(stop):
        os.remove(stop)                               # an old STOP must not end this recording at once
    busy = [a for a in active_sessions() if a.get("pid") != os.getpid()]
    if busy:
        say("NOTE: another process is recording right now: " + ", ".join(os.path.basename(a["session"]) for a in busy)
            + "  (its cameras cannot be opened twice)")
    say("opening cameras ...")
    caps = _open_cameras(roles, opener, say)
    if not caps:
        say("no camera opened (in use by a run? unplugged?).  Recording robot + screens only.")
    sess = Session(label, mode="record", cfg=cfg, robot=robot, screens=screens, **session_kw)
    readers = {r: FrameReader(c, r, tap=sess.sink(r)) for r, c in caps.items()}
    with open(os.path.join(S.capture_root(), "LAST_SESSION.txt"), "w", encoding="utf-8") as f:
        f.write(sess.folder + "\n")
    say(f"RECORDING {sorted(caps) or 'no cameras'} -> {sess.folder}")
    say("Stop: double-click scripts\\CAPTURE_STOP.bat (or Ctrl+C here).  Snapshot: CAPTURE_SNAPSHOT.bat.")
    why = "?"
    last_print = 0.0
    t0 = time.monotonic()
    closing = {"why": None}
    old_break = None
    try:                                              # Windows: closing the console window sends SIGBREAK; stop cleanly
        import signal
        import threading
        if hasattr(signal, "SIGBREAK") and threading.current_thread() is threading.main_thread():
            old_break = signal.signal(signal.SIGBREAK, lambda *a: closing.update(why="window closed"))
    except Exception:                                 # noqa: BLE001
        old_break = None
    try:
        while True:
            time.sleep(0.2)
            if closing["why"]:
                why = closing["why"]
                break
            if os.path.exists(stop):
                why = "STOP file"
                break
            if time.monotonic() - t0 >= limit_s:
                why = f"time limit {limit_s / 60:.0f} min"
                break
            free = S.free_gb(sess.folder)
            if free == free and free < min_free:
                why = f"disk low ({free:.1f} GB free < {min_free} GB)"
                break
            if time.monotonic() - last_print >= 5.0:
                last_print = time.monotonic()
                say("  " + sess.status())
    except KeyboardInterrupt:
        why = "Ctrl+C"
    if old_break is not None:
        try:
            import signal
            signal.signal(signal.SIGBREAK, old_break)
        except Exception:                             # noqa: BLE001
            pass
    say(f"stopping ({why}) ...")
    sess.event("stop_reason", reason=why)
    _close_cameras(readers, caps)
    m = sess.close()
    try:
        os.remove(stop)
    except OSError:
        pass
    n = sum(c["video_frames"] for c in m["cameras"].values())
    d = sum(c["dropped"] for c in m["cameras"].values())
    say(f"saved {sess.folder}")
    say(f"  {m['duration_s']:.0f} s, {n} video frames, {d} dropped, {m['bytes'] / 1e6:.0f} MB, codec {m['video']['codec']}")
    m["folder"] = sess.folder
    m["stop_reason"] = why
    return m


def request_stop() -> str:
    p = S.stop_file()
    with open(p, "w", encoding="utf-8") as f:
        f.write(time.strftime("%Y-%m-%d %H:%M:%S") + "\n")
    return p


def snap(label: str = "snap", opener: Optional[Callable] = None, wait_s: float = 6.0, say=print, **session_kw) -> dict:
    """Snapshot: a running recorder or tapped run takes it (request file); otherwise open the cameras once."""
    label = S.safe(label or "snap")
    act = active_sessions()
    root = S.capture_root()
    if act:
        p = os.path.join(root, f"SNAP_{time.strftime('%Y%m%d_%H%M%S')}_{os.getpid()}.req")
        with open(p, "w", encoding="utf-8") as f:
            f.write(label)
        t0 = time.monotonic()
        while os.path.exists(p) and time.monotonic() - t0 < wait_s:
            time.sleep(0.1)
        if not os.path.exists(p):
            where = ", ".join(os.path.basename(a["session"]) for a in act)
            say(f"snapshot '{label}' taken by the running recorder: {where} (snaps/ folder)")
            return {"how": "request", "sessions": [a["session"] for a in act]}
        os.remove(p)
        say("the running recorder did not answer; taking the snapshot here")
    from realcam.cameras import FrameReader
    caps = _open_cameras(S.load()["record"]["roles"], opener, say)
    sess = Session(f"snap-{label}", mode="snap", video=False, still_every=0, **session_kw)
    readers = {r: FrameReader(c, r, tap=sess.sink(r)) for r, c in caps.items()}
    time.sleep(0.3)
    k = sess.snapshot(label)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0 and len(sess.snaps[k]["files"]) < len(caps) + (1 if sess.screens and not sess.screens.failed else 0):
        time.sleep(0.05)
    if sess.robot is not None:                        # one robot poll, if it answers quickly
        t1 = time.monotonic()
        while sess.robot.n == 0 and time.monotonic() - t1 < 2.0:
            time.sleep(0.05)
        sess.snaps[k]["robot_pose"] = sess.robot.last_pose
    _close_cameras(readers, caps)
    m = sess.close()
    say(f"snapshot '{label}': {sorted(sess.snaps[k]['files'])} -> {sess.folder}")
    if not caps:
        say("  (no camera opened: in use by a run without the tap? unplugged?)")
    return {"how": "own", "folder": sess.folder, "files": sess.snaps[k]["files"], "manifest": m}
