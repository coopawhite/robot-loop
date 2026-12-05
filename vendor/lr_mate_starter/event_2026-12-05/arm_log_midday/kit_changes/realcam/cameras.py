"""Opening the webcams (Windows: DirectShow), cams.json, intrinsics.json, poses.json, and loading saved images."""
from __future__ import annotations

import os
import threading
import time
from typing import Dict, Optional

import cv2
import numpy as np

from . import paths
from .geometry import c920_estimate, pose_Rt, scaled_K

ROLES = ("A", "B", "wrist")


def _backend():
    return cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY


def gui_ok() -> bool:
    """False with opencv-python-headless (no windows).  Fix: scripts\\realcam_setup.bat"""
    try:
        cv2.namedWindow("_realcam_probe", cv2.WINDOW_NORMAL)
        cv2.destroyWindow("_realcam_probe")
        return True
    except cv2.error:
        return False


_ROT = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}


def rotate_frame(f, rotate: int = 0):
    """Turn a frame by 0/90/180/270 degrees clockwise (for a camera mounted upside down or sideways)."""
    r = int(rotate or 0) % 360
    return f if f is None or r == 0 else cv2.rotate(f, _ROT[r])


class RotatedCapture:
    """A cv2.VideoCapture whose read() returns frames already turned the right way up."""

    def __init__(self, cap, rotate: int):
        self.cap, self.rotate = cap, int(rotate) % 360

    def read(self):
        ok, f = self.cap.read()
        return ok, (rotate_frame(f, self.rotate) if ok else f)

    def retrieve(self, *a):
        ok, f = self.cap.retrieve(*a)
        return ok, (rotate_frame(f, self.rotate) if ok else f)

    def __getattr__(self, name):          # grab, release, set, get, isOpened ...
        return getattr(self.cap, name)


def open_cam(index: int, res=(1920, 1080), mjpg: bool = True, focus: Optional[float] = 0.0,
             exposure: Optional[float] = None, wb: Optional[float] = None, rotate: int = 0):
    """Returns (cap or None, info).  focus None = leave autofocus on; exposure/wb None = leave auto.
    rotate: 0/90/180/270 degrees clockwise, applied to every frame read (camera mounted upside down = 180)."""
    if int(rotate or 0) % 360 not in (0, 90, 180, 270):
        raise SystemExit(f"rotate must be 0, 90, 180 or 270 (got {rotate})")
    cap = cv2.VideoCapture(int(index), _backend())
    info = {"index": int(index), "opened": bool(cap.isOpened())}
    if not cap.isOpened():
        cap.release()
        return None, info
    if mjpg:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, res[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, res[1])
    notes = []
    try:                                   # keep the driver queue short (ignored by backends that can't)
        if cap.set(cv2.CAP_PROP_BUFFERSIZE, 1):
            notes.append("buffer 1")
    except cv2.error:
        pass
    if focus is not None:
        try:
            cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
            cap.set(cv2.CAP_PROP_FOCUS, float(focus))
            notes.append(f"focus locked {cap.get(cv2.CAP_PROP_FOCUS):.0f}")
        except cv2.error:
            notes.append("focus lock not supported")
    if exposure is not None:
        try:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25 if os.name != "nt" else 0)   # manual
            cap.set(cv2.CAP_PROP_EXPOSURE, float(exposure))
            notes.append(f"exposure {cap.get(cv2.CAP_PROP_EXPOSURE):.1f}")
        except cv2.error:
            notes.append("exposure lock not supported")
    if wb is not None:
        try:
            cap.set(cv2.CAP_PROP_AUTO_WB, 0)
            cap.set(cv2.CAP_PROP_WB_TEMPERATURE, float(wb))
            notes.append(f"white balance {cap.get(cv2.CAP_PROP_WB_TEMPERATURE):.0f}")
        except cv2.error:
            notes.append("white balance lock not supported")
    if int(rotate or 0) % 360:
        cap = RotatedCapture(cap, rotate)
        notes.append(f"rotated {int(rotate) % 360}")
    ok, f = cap.read()
    if not ok or f is None:
        info["opened"] = False
        cap.release()
        return None, info
    fcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    info.update({"size": [int(f.shape[1]), int(f.shape[0])],
                 "fourcc": "".join(chr((fcc >> 8 * i) & 0xFF) for i in range(4)) if fcc > 0 else "?",
                 "notes": notes})
    return cap, info


def grab(cap, flush: int = 3):
    """Read one frame after throwing `flush` away.  NOT fresh on Windows: the driver queue (DirectShow / MSMF)
    keeps frames while nobody reads, so a few grabs straight after a move still show the arm BEFORE it (5 Dec).
    Anything that must see the arm where it is now uses FreshCams.fresh_frames(after=...)."""
    for _ in range(flush):
        cap.grab()
    ok, f = cap.read()
    return f if ok else None


# ------------------------------------------------------------------ optional recording tap (capture/tap.py)
def _tap_for(role: str):
    """The in-process recorder's sink for this camera, or None (tap off, the default, or capture/ missing).
    Never raises: recording must not stop a run."""
    try:
        from capture import tap as _tap
        return _tap.sink_for(role)
    except Exception:                                   # noqa: BLE001
        return None


def _tap_wants(sink, t0: float) -> bool:
    try:
        return bool(sink.wants(t0))
    except Exception:                                   # noqa: BLE001
        return False


def _tap_offer(sink, f, t0: float) -> None:
    try:
        sink.offer(f, t0)
    except Exception:                                   # noqa: BLE001
        pass


def _tap_offer_still(sink, f) -> None:
    try:
        sink.offer(f, time.monotonic(), still=True, video=False)
    except Exception:                                   # noqa: BLE001
        pass


# ------------------------------------------------------------------ frames taken strictly after a moment
class FrameReader:
    """One camera, read by a background thread that never stops grabbing, so the driver queue stays empty and
    every grab waits for a NEW picture.  Each grab is stamped with time.monotonic() at its START: the picture
    it returns cannot be older than the previous grab, so "grab started after t" means "taken after t" give or
    take one frame period (the settle time covers that).  Only grabs someone asked for are decoded (retrieve),
    so an idle reader costs almost nothing.  Works with RotatedCapture (its retrieve() turns the frame)."""

    def __init__(self, cap, role: str = "", tap=None):
        self.cap, self.role = cap, role
        self.tap = tap if tap is not None else _tap_for(role)   # capture/ recorder; None = off (the default)
        self.cond = threading.Condition()
        self.frame, self.t, self.n = None, None, 0       # newest decoded frame and its grab start time
        self.last_grab = None                            # newest grab (decoded or not)
        self.want = None                                 # decode the next grab that starts at or after this
        self.err = None
        self._stop = False
        self.th = threading.Thread(target=self._run, name=f"cam-{role}", daemon=True)
        self.th.start()

    def _run(self):
        while not self._stop:
            t0 = time.monotonic()
            try:
                ok = bool(self.cap.grab())
            except Exception as e:                      # noqa: BLE001 -- a camera problem is "no frame"
                ok, self.err = False, f"{type(e).__name__}: {e}"
            if not ok:
                time.sleep(0.02)
                continue
            self.last_grab = t0
            with self.cond:
                want = self.want
            tap = self.tap is not None and _tap_wants(self.tap, t0)
            if (want is None or t0 < want) and not tap:
                continue
            try:
                ok, f = self.cap.retrieve()
            except Exception as e:                      # noqa: BLE001
                ok, f, self.err = False, None, f"{type(e).__name__}: {e}"
            if tap and ok and f is not None:
                _tap_offer(self.tap, f, t0)             # never blocks: a full recorder queue drops and counts
            if ok and f is not None and not (want is None or t0 < want):
                with self.cond:
                    self.frame, self.t, self.n = f, t0, self.n + 1
                    if self.want is not None and t0 >= self.want:
                        self.want = None
                    self.cond.notify_all()

    def request(self, after: float):
        """Ask for a frame from a grab that starts at or after `after` (monotonic s)."""
        with self.cond:
            if not (self.frame is not None and self.t >= after):
                self.want = after if self.want is None else min(self.want, after)

    def frame_after(self, after: float, timeout: float):
        """(frame, grab start time) for the first grab starting at or after `after`; (None, t of the newest
        frame) if none came within `timeout` seconds."""
        deadline = time.monotonic() + max(0.0, timeout)
        with self.cond:
            while True:
                if self.frame is not None and self.t >= after:
                    return self.frame, self.t
                self.want = after if self.want is None else min(self.want, after)
                left = deadline - time.monotonic()
                if left <= 0:
                    return None, self.t
                self.cond.wait(left)

    def stop(self, join_s: float = 2.0) -> bool:
        """Stop the thread; True if it has ended (then the capture may be released)."""
        self._stop = True
        self.th.join(join_s)
        return not self.th.is_alive()


class FreshCams:
    """FreshCams({"A": cap, "B": cap, "wrist": cap}).fresh_frames(after=t) -> ({role: img}, {role: info}).

    Every returned picture comes from a grab that started at or after `after` (time.monotonic()), e.g. the
    moment the arm arrived plus a settle time.  A camera that gives nothing fresh within `timeout` is left out
    of the frames (= not seen), never a stale picture.  Caps that are None are skipped."""

    def __init__(self, caps: Dict[str, object]):
        self.caps = {r: c for r, c in caps.items() if c is not None}
        self.readers = {r: FrameReader(c, r) for r, c in self.caps.items()}

    def fresh_frames(self, after: Optional[float] = None, timeout: float = 1.5):
        after = time.monotonic() if after is None else float(after)
        for rd in self.readers.values():            # every camera starts decoding at once
            rd.request(after)
        deadline = time.monotonic() + max(0.0, timeout)
        frames, info = {}, {}
        for r, rd in self.readers.items():
            f, t = rd.frame_after(after, deadline - time.monotonic())
            if f is not None:
                frames[r] = f
                info[r] = {"fresh": True, "after_s": round(t - after, 3)}
            else:
                info[r] = {"fresh": False, "note": f"no frame newer than the cut-off within {timeout:.1f} s"
                           + (f" ({rd.err})" if rd.err else "")}
        return frames, info

    def close(self, release: bool = True):
        for r, rd in self.readers.items():
            ended = rd.stop()
            if release and ended:                    # never release a capture a thread is still grabbing from
                try:
                    rd.cap.release()
                except Exception:                    # noqa: BLE001
                    pass
        self.readers, self.caps = {}, {}


def cams_cfg() -> dict:
    return paths.load("cams.json", {}) or {}


def open_role(role: str, cfg: Optional[dict] = None):
    cfg = cfg or cams_cfg()
    if role not in cfg:
        raise SystemExit(f"camera {role} not assigned: run  python -m realcam list")
    c = cfg[role]
    cap, info = open_cam(c["index"], tuple(c.get("res", (1920, 1080))), c.get("mjpg", True), c.get("focus", 0.0),
                         c.get("exposure"), c.get("wb"), c.get("rotate", 0))
    if cap is None:
        raise SystemExit(f"camera {role} (index {c['index']}) did not open: replugged? run  python -m realcam list")
    time.sleep(0.3)
    return cap, info


def parse_images(spec: Optional[str]) -> Dict[str, str]:
    """'A=path,B=path' -> {"A": path, "B": path}."""
    out = {}
    if not spec:
        return out
    for part in spec.split(","):
        k, _, v = part.partition("=")
        out[k.strip()] = v.strip()
    return out


def frames_for(roles, images: Optional[str] = None) -> Dict[str, np.ndarray]:
    """One fresh frame per role, from the cameras or from --images files."""
    imgs = parse_images(images)
    out = {}
    cfg = cams_cfg()
    for r in roles:
        if r in imgs:
            f = cv2.imread(imgs[r])
            if f is None:
                raise SystemExit(f"cannot read {imgs[r]}")
            out[r] = f
        elif not imgs:
            cap, _ = open_role(r, cfg)
            out[r] = grab(cap, 5)
            cap.release()
            if out[r] is not None:                      # recording tap (off by default): keep this still too
                sink = _tap_for(r)
                if sink is not None:
                    _tap_offer_still(sink, out[r])
    return out


def intrinsics_for(role: str, w: int, h: int):
    """(K, dist, source) for a w x h image of camera role; the C920 ESTIMATE if nothing was calibrated."""
    allc = paths.load("intrinsics.json", {}) or {}
    intr = allc.get(role) or c920_estimate(w, h)
    K, d = scaled_K(intr, w, h)
    return K, d, intr.get("source", "?")


def cam_models(frames: Dict[str, np.ndarray], relocate: bool = True, min_markers: int = 8,
               max_rms_px: float = 2.5) -> Dict[str, dict]:
    """{"A": {"K", "dist", "R", "t", "pose_src"}} for the roles that have a saved pose (poses.json).

    relocate=True (the default) re-solves each camera's pose from the sheet markers in THIS frame when at least
    `min_markers` are visible and the fit is good (rms under `max_rms_px`), so a pole camera that was bumped
    or sagged slightly since `locate` costs nothing: every look measures it again.  It falls back to the saved
    pose when too few markers show (cubes or the arm covering the sheet).  `pose_src` says which was used and
    `moved_deg` how far the live pose has turned from the saved one."""
    from .sheet import detect_markers, locate_camera
    poses = paths.load("poses.json", {}) or {}
    out = {}
    for r, img in frames.items():
        if r not in poses:
            continue
        h, w = img.shape[:2]
        p = poses[r]
        if p.get("size") and list(p["size"]) != [w, h]:
            raise SystemExit(f"camera {r}: image {w}x{h} but the pose was found at {p['size']}: re-run locate")
        K = np.array(p["K"], float) if "K" in p else intrinsics_for(r, w, h)[0]
        d = np.array(p.get("dist", [0.0] * 5), float)
        R, t = pose_Rt(p)
        m = {"K": K, "dist": d, "R": R, "t": t, "pose_src": "saved", "moved_deg": 0.0}
        if relocate:
            try:
                live = locate_camera(detect_markers(img), K, d, min_markers)
                if live["rms_px"] <= max_rms_px:
                    Rl, tl = pose_Rt(live)
                    ang = float(np.degrees(np.arccos(np.clip((np.trace(Rl @ R.T) - 1) / 2, -1, 1))))
                    m.update({"R": Rl, "t": tl, "pose_src": f"live ({live['n_markers']} markers)",
                              "moved_deg": round(ang, 2)})
            except ValueError:
                pass
        out[r] = m
    return out
