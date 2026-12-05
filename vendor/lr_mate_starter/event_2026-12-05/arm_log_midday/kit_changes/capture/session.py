"""A capture session: one folder, one clock, per-camera sinks that write on their own threads.

    runs/capture/<YYYYMMDD_HHMMSS>_<label>/
        manifest.json        what, when, cameras, counts, sizes, codec, versions (rewritten every 10 s; "complete")
        NOTES.txt            one line for the operator to fill in later
        events.jsonl         start / snapshot / drops / screens off / stop
        video/<role>_<seg:03d>.mp4|.avi   continuous video per camera (scaled), one piece per segment_s
        index_<role>.csv     one row per frame written: n, role, t_mono, t_wall, wall_iso, grab_n, video_file,
                             video_frame, still_file, snap_file, dropped_total, queue_len
        stills/<role>/<n:06d>_<HHMMSS>.jpg     full-resolution stills every stills.every_s
        snaps/<k:03d>_<label>/<label>_cam_a.jpg   on-demand snapshots (full resolution; issue-21 naming)
        robot.jsonl          robot pose (READ-ONLY poll), same clocks
        screens/ + screens.csv   laptop screen grabs
        calib/               copies of the calibration in force

Clocks: t_mono = time.monotonic() of THIS process (a frame's is the start of its grab); t_wall = t_mono +
manifest clock.wall_minus_mono, so every stream lines up exactly, and with time.time() stamps in other logs.

A sink's offer() never blocks the caller: it puts the frame on a bounded queue or, when the queue is full,
counts a drop (dropped_total in the index and the manifest).  The writer thread does every resize and encode."""
from __future__ import annotations

import csv
import json
import os
import platform
import queue
import shutil
import sys
import threading
import time
from typing import Callable, Dict, Optional

import cv2
import numpy as np

from . import settings as S
from .screens import ScreenGrabber, _iso

CALIB_FILES = ("cams.json", "poses.json", "sheet2robot.json", "tool.json", "intrinsics.json", "colours.json",
               "cubes.json", "wrist_auto.json")
_CODEC_CACHE: Dict[str, tuple] = {}


# ------------------------------------------------------------------ codec
def probe_codec(folder: str, codecs) -> tuple:
    """First (fourcc, ext) that writes a small clip AND reads it back here; ("", "") if none (stills only)."""
    key = json.dumps(codecs)
    if key in _CODEC_CACHE:
        return _CODEC_CACHE[key]
    tried = []
    for fcc, ext in codecs:
        p = os.path.join(folder, f"_probe{ext}")
        try:
            w = cv2.VideoWriter(p, cv2.VideoWriter_fourcc(*fcc), 10.0, (64, 48))
            ok = w.isOpened()
            if ok:
                for k in range(5):
                    w.write(np.full((48, 64, 3), 40 * k, np.uint8))
            w.release()
            n = 0
            if ok and os.path.isfile(p) and os.path.getsize(p) > 0:
                c = cv2.VideoCapture(p)
                while c.read()[0]:
                    n += 1
                c.release()
            tried.append(f"{fcc}{ext}:{n}")
            if n >= 3:
                _CODEC_CACHE[key] = (fcc, ext)
                return fcc, ext
        except Exception as e:                       # noqa: BLE001
            tried.append(f"{fcc}{ext}:{type(e).__name__}")
        finally:
            try:
                os.remove(p)
            except OSError:
                pass
    _CODEC_CACHE[key] = ("", "")
    return "", ""


def versions() -> dict:
    v = {"python": sys.version.split()[0], "platform": platform.platform(), "opencv": cv2.__version__,
         "numpy": np.__version__}
    try:
        import PIL
        v["pillow"] = PIL.__version__
    except Exception:                                # noqa: BLE001
        v["pillow"] = None
    return v


def copy_calibration(folder: str) -> list:
    """realcam calibration files + config/hackathon_cell.json limits -> folder/calib/."""
    d = os.path.join(folder, "calib")
    os.makedirs(d, exist_ok=True)
    out = []
    try:
        from realcam import paths as RP
        cfg_dir = RP.cfg_dir()
    except Exception:                                # noqa: BLE001
        cfg_dir = os.path.join(S.ROOT, "realcam")
    for name in CALIB_FILES:
        p = os.path.join(cfg_dir, name)
        if os.path.isfile(p):
            shutil.copy2(p, os.path.join(d, name))
            out.append(f"calib/{name}")
    hk = os.path.join(S.ROOT, "config", "hackathon_cell.json")
    try:
        with open(hk, encoding="utf-8") as f:
            cell = json.load(f)
        keep = {k: cell[k] for k in ("limits", "controller_limits", "height_limit", "pr21_mm", "cube_set", "layout")
                if k in cell}
        with open(os.path.join(d, "hackathon_cell_limits.json"), "w", encoding="utf-8") as f:
            json.dump(keep, f, indent=1)
        out.append("calib/hackathon_cell_limits.json")
    except (OSError, ValueError):
        pass
    return out


# ------------------------------------------------------------------ one camera
class CameraSink:
    """Takes frames from a grab loop (offer) and writes video / stills / snapshots on its own thread."""

    def __init__(self, session: "Session", role: str):
        self.s, self.role = session, role
        cfg = session.cfg
        self.fps = float(cfg["video"]["fps"]) if session.video else 0.0
        self.period = 1.0 / self.fps if self.fps > 0 else None
        self.scale = float(cfg["video"]["scale"])
        self.segment_s = float(cfg["video"]["segment_s"])
        self.still_every = float(session.still_every)
        self.q: "queue.Queue" = queue.Queue(maxsize=max(1, int(cfg["queue_frames"])))
        self.last_video = -1e18
        self.last_still = -1e18
        self.snap: Optional[tuple] = None             # (k, label) waiting for the next frame
        self.offered = self.queued = self.dropped = self.dropped_snaps = 0
        self.grab_n = 0
        self.n = 0                                    # rows written
        self.video_frames = self.stills = self.snaps = 0
        self.bytes = 0
        self.segments: list = []
        self._vw = None
        self._seg_t0 = None
        self._seg_frames = 0
        self._seg_size = None
        self._last_t = None
        self.err = None
        self._stop = threading.Event()
        self.idx_path = os.path.join(session.folder, f"index_{S.safe(role)}.csv")
        self._fh = open(self.idx_path, "a", newline="", encoding="utf-8")
        self._csv = csv.writer(self._fh)
        self._csv.writerow(["n", "role", "t_mono", "t_wall", "wall_iso", "grab_n", "video_file", "video_frame",
                            "still_file", "snap_file", "dropped_total", "queue_len"])
        self._last_flush = time.monotonic()
        self.th = threading.Thread(target=self._run, name=f"capture-{role}", daemon=True)
        self.th.start()

    # ---- called from the camera's grab loop: must stay cheap and never block
    def wants(self, t0: float) -> bool:
        if self._stop.is_set():
            return False
        if self.snap is not None:
            return True
        if self.period is not None and t0 - self.last_video >= 0.9 * self.period:
            return True
        return self.still_every > 0 and t0 - self.last_still >= self.still_every

    def offer(self, frame, t0: float, still: bool = False, video: bool = True) -> bool:
        """Hand one frame over (read-only: never modified).  False if dropped (queue full) or not wanted."""
        self.grab_n += 1
        if self._stop.is_set() or frame is None:
            return False
        vid = bool(video) and self.period is not None and t0 - self.last_video >= 0.9 * self.period
        stl = bool(still) or (self.still_every > 0 and t0 - self.last_still >= self.still_every)
        snap = self.snap
        if not (vid or stl or snap):
            return False
        self.offered += 1
        if vid:
            self.last_video = t0
        if stl:
            self.last_still = t0
        try:
            self.q.put_nowait((frame, t0, vid, stl, snap, self.grab_n))
        except queue.Full:
            self.dropped += 1
            if snap is not None:
                self.dropped_snaps += 1               # snapshot stays pending: the next grab tries again
            return False
        if snap is not None:
            self.snap = None
        self.queued += 1
        return True

    # ---- writer thread
    def _open_segment(self, size, t0):
        self._close_segment()
        fcc, ext = self.s.codec
        if not fcc:
            return
        k = len(self.segments)
        rel = f"video/{S.safe(self.role)}_{k:03d}{ext}"
        os.makedirs(os.path.join(self.s.folder, "video"), exist_ok=True)
        vw = cv2.VideoWriter(os.path.join(self.s.folder, rel), cv2.VideoWriter_fourcc(*fcc), self.fps or 10.0, size)
        if fcc == "MJPG":
            try:
                vw.set(cv2.VIDEOWRITER_PROP_QUALITY, float(self.s.cfg["video"]["mjpg_quality"]))
            except Exception:                         # noqa: BLE001
                pass
        if not vw.isOpened():
            self.err = f"video writer {fcc} did not open for {rel}"
            self.s.event("video_error", role=self.role, error=self.err)
            return
        self._vw, self._seg_t0, self._seg_frames, self._seg_size = vw, t0, 0, size
        self.segments.append({"file": rel, "t_mono_start": round(t0, 4), "frames": 0})

    def _close_segment(self):
        if self._vw is not None:
            self._vw.release()
            self._vw = None
            seg = self.segments[-1]
            seg["frames"] = self._seg_frames
            p = os.path.join(self.s.folder, seg["file"])
            seg["bytes"] = os.path.getsize(p) if os.path.isfile(p) else 0
            self.bytes += seg["bytes"]

    def _write(self, item):
        frame, t0, vid, stl, snap, gn = item
        wall = t0 + self.s.offset
        vfile, vframe, sfile, pfile = "", "", "", ""
        q = int(self.s.cfg["stills"]["jpeg_quality"])
        if vid and self.s.codec[0]:
            h, w = frame.shape[:2]
            size = (max(2, int(round(w * self.scale / 2)) * 2), max(2, int(round(h * self.scale / 2)) * 2))
            if self._vw is None or size != self._seg_size or t0 - self._seg_t0 >= self.segment_s:
                self._open_segment(size, t0)
            if self._vw is not None:
                small = frame if (w, h) == size else cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
                if small.ndim == 2:
                    small = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR)
                self._vw.write(small)
                vfile, vframe = self.segments[-1]["file"], self._seg_frames
                self._seg_frames += 1
                self.segments[-1]["frames"] = self._seg_frames
                self.video_frames += 1
        hhmmss = time.strftime("%H%M%S", time.localtime(wall))
        if stl:
            d = os.path.join(self.s.folder, "stills", S.safe(self.role))
            os.makedirs(d, exist_ok=True)
            sfile = f"stills/{S.safe(self.role)}/{self.n:06d}_{hhmmss}.jpg"
            cv2.imwrite(os.path.join(self.s.folder, sfile), frame, [cv2.IMWRITE_JPEG_QUALITY, q])
            self.bytes += os.path.getsize(os.path.join(self.s.folder, sfile))
            self.stills += 1
        if snap is not None:
            k, label = snap
            sub = f"snaps/{k:03d}_{S.safe(label)}"
            os.makedirs(os.path.join(self.s.folder, sub), exist_ok=True)
            pfile = f"{sub}/{S.safe(label)}_{S.cam_name(self.role)}.jpg"
            cv2.imwrite(os.path.join(self.s.folder, pfile), frame, [cv2.IMWRITE_JPEG_QUALITY, q])
            self.bytes += os.path.getsize(os.path.join(self.s.folder, pfile))
            self.snaps += 1
            self.s.snap_done(k, self.role, pfile, t0)
        self._csv.writerow([self.n, self.role, f"{t0:.4f}", f"{wall:.4f}", _iso(wall), gn, vfile, vframe, sfile, pfile,
                            self.dropped, self.q.qsize()])
        self.n += 1
        self._last_t = t0
        now = time.monotonic()
        if now - self._last_flush > 1.0:
            self._fh.flush()
            self._last_flush = now

    def _run(self):
        while True:
            try:
                item = self.q.get(timeout=0.2)
            except queue.Empty:
                if self._stop.is_set():
                    break
                continue
            try:
                self._write(item)
            except Exception as e:                    # noqa: BLE001 -- a bad frame never ends the recording
                self.err = f"{type(e).__name__}: {e}"[:200]
                self.s.event("write_error", role=self.role, error=self.err)

    def close(self, timeout: float = 20.0):
        """Stop taking frames, write what is queued, close the video and the index."""
        self._stop.set()
        self.th.join(timeout)
        self._close_segment()
        try:
            self._fh.flush()
            self._fh.close()
        except Exception:                             # noqa: BLE001
            pass

    def summary(self) -> dict:
        return {"rows": self.n, "video_frames": self.video_frames, "stills": self.stills, "snaps": self.snaps,
                "offered": self.offered, "dropped": self.dropped, "dropped_snaps": self.dropped_snaps,
                "grabs_seen": self.grab_n, "index": os.path.basename(self.idx_path),
                "segments": list(self.segments), "bytes": self.bytes, "error": self.err}


# ------------------------------------------------------------------ the session
class Session:
    def __init__(self, label: str, mode: str, cfg: Optional[dict] = None, root: Optional[str] = None,
                 video: bool = True, still_every: Optional[float] = None, robot: bool = True,
                 robot_hz: Optional[float] = None, regs_every: Optional[int] = None, screens: bool = True,
                 screen_every: Optional[float] = None, state_fn: Optional[Callable] = None,
                 regs_fn: Optional[Callable] = None, screen_fn: Optional[Callable] = None,
                 housekeeping: bool = True):
        self.cfg = cfg or S.load()
        self.root = root or S.capture_root()
        self.mode, self.label = mode, S.safe(label)
        base = os.path.join(self.root, f"{S.stamp()}_{self.label}")
        folder, k = base, 1
        while os.path.exists(folder):
            k += 1
            folder = f"{base}_{k}"
        os.makedirs(folder)
        self.folder = folder
        self.name = os.path.basename(folder)
        self.t_start_mono = time.monotonic()
        self.offset = time.time() - self.t_start_mono          # wall = mono + offset
        self.video = bool(video)
        self.still_every = float(self.cfg["stills"]["every_s"] if still_every is None else still_every)
        self.codec = probe_codec(folder, self.cfg["video"]["codecs"]) if self.video else ("", "")
        self.sinks: Dict[str, CameraSink] = {}
        self._lock = threading.Lock()
        self._ev = open(os.path.join(folder, "events.jsonl"), "a", encoding="utf-8")
        self._ev_lock = threading.Lock()
        self.snaps: list = []
        self.closed = False
        self.notes_path = os.path.join(folder, "NOTES.txt")
        with open(self.notes_path, "w", encoding="utf-8") as f:
            f.write(f"{self.name}  ({mode})  operator notes: what was on the table, what the arm did, "
                    f"anything odd -> \n")
        self.calib = copy_calibration(folder)
        self.event("start", mode=mode, label=self.label, codec="".join(self.codec) or "none (stills only)",
                   pid=os.getpid(), argv=sys.argv[:6])
        # robot
        self.robot = None
        if robot:
            rc = self.cfg["robot"]
            try:
                from .robotlog import RobotPoller
                self.robot = RobotPoller(os.path.join(folder, "robot.jsonl"), self.offset,
                                         hz=rc["hz"] if robot_hz is None else robot_hz,
                                         regs_every=rc["regs_every"] if regs_every is None else regs_every,
                                         host=rc["host"], timeout=float(rc["timeout_s"]),
                                         state_fn=state_fn, regs_fn=regs_fn)
            except Exception as e:                    # noqa: BLE001
                self.event("robot_off", reason=f"{type(e).__name__}: {e}"[:200])
        # screens
        sc = self.cfg["screens"]
        self.screen_every = float(sc["every_s"] if screen_every is None else screen_every)
        self.screens = (ScreenGrabber(folder, self.offset, sc["jpeg_quality"], sc["max_width"], screen_fn,
                                      note=lambda k, d: self.event(k, **d)) if screens else None)
        self._last_screen = -1e18
        self._last_manifest = -1e18
        self._last_beat = -1e18
        self._stop = threading.Event()
        self.active_path = os.path.join(self.root, f"ACTIVE_{os.getpid()}.json")
        self.write_manifest()
        self.hk = None
        if housekeeping:
            self.hk = threading.Thread(target=self._housekeep, name="capture-housekeeping", daemon=True)
            self.hk.start()

    # ---- events
    def event(self, kind: str, **data):
        t = time.monotonic()
        rec = {"t_mono": round(t, 4), "t_wall": round(t + self.offset, 4), "kind": kind}
        rec.update(data)
        with self._ev_lock:
            try:
                self._ev.write(json.dumps(rec, default=str) + "\n")
                self._ev.flush()
            except ValueError:
                pass

    # ---- cameras
    def sink(self, role: str) -> CameraSink:
        with self._lock:
            if role not in self.sinks:
                self.sinks[role] = CameraSink(self, role)
                self.event("camera", role=role)
            return self.sinks[role]

    # ---- snapshots
    def snapshot(self, label: str = "snap") -> int:
        """Full-resolution picture from every camera at its next grab + a screen grab + the robot pose now."""
        k = len(self.snaps)
        label = S.safe(label or "snap")
        t = time.monotonic()
        rec = {"k": k, "label": label, "t_mono": round(t, 4), "t_wall": round(t + self.offset, 4), "files": {},
               "robot_pose": None if self.robot is None else self.robot.last_pose}
        self.snaps.append(rec)
        for s in list(self.sinks.values()):
            s.snap = (k, label)
        if self.screens is not None:
            rel = self.screens.grab(tag=f"snap{k:03d}")
            if rel:
                rec["files"]["screen"] = rel
        self.event("snapshot", k=k, label=label, cameras=sorted(self.sinks))
        return k

    def snap_done(self, k, role, rel, t0):
        try:
            self.snaps[k]["files"][role] = rel
            self.snaps[k].setdefault("t_mono_frames", {})[role] = round(t0, 4)
        except IndexError:
            pass

    def _take_requests(self):
        """SNAP*.req files in the capture root (CAPTURE_SNAPSHOT.bat) -> a snapshot here."""
        try:
            names = sorted(n for n in os.listdir(self.root) if n.startswith("SNAP") and n.endswith(".req"))
        except OSError:
            return
        for n in names:
            src = os.path.join(self.root, n)
            dst = os.path.join(self.folder, "events_" + n)
            try:
                os.replace(src, dst)                  # claim it (another process may race for it)
            except OSError:
                continue
            try:
                with open(dst, encoding="utf-8") as f:
                    label = f.read().strip() or "snap"
            except OSError:
                label = "snap"
            try:
                os.remove(dst)
            except OSError:
                pass
            self.snapshot(label)

    # ---- housekeeping thread: screens, snapshot requests, heartbeat, manifest
    def tick(self):
        now = time.monotonic()
        if self.screens is not None and self.screen_every > 0 and now - self._last_screen >= self.screen_every:
            self._last_screen = now
            self.screens.grab()
        self._take_requests()
        if now - self._last_beat >= 1.0:
            self._last_beat = now
            self._beat()
        if now - self._last_manifest >= 10.0:
            self._last_manifest = now
            self.write_manifest()

    def _housekeep(self):
        while not self._stop.wait(0.25):
            try:
                self.tick()
            except Exception as e:                    # noqa: BLE001
                self.event("housekeeping_error", error=f"{type(e).__name__}: {e}"[:200])

    def _beat(self):
        d = {"pid": os.getpid(), "session": self.folder, "mode": self.mode, "wall": time.time(),
             "cameras": sorted(self.sinks)}
        tmp = self.active_path + ".tmp"
        try:
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(d, f)
            os.replace(tmp, self.active_path)
        except OSError:
            pass

    # ---- status / manifest
    def status(self) -> str:
        parts = []
        for r, s in sorted(self.sinks.items()):
            parts.append(f"{r}: {s.video_frames}v/{s.stills}s" + (f" DROP {s.dropped}" if s.dropped else ""))
        mb = self.bytes() / 1e6
        rob = "" if self.robot is None else self.robot.status()
        scr = "" if self.screens is None else (f"screens {self.screens.n}" if not self.screens.failed else "screens OFF")
        return (f"{time.monotonic() - self.t_start_mono:6.0f} s  " + "  ".join(parts) +
                f"  {mb:.0f} MB  {S.free_gb(self.folder):.1f} GB free  {rob}  {scr}")

    def bytes(self) -> int:
        total = 0
        for dp, _, fs in os.walk(self.folder):
            for f in fs:
                try:
                    total += os.path.getsize(os.path.join(dp, f))
                except OSError:
                    pass
        return total

    def write_manifest(self, complete: bool = False):
        m = {"session": self.name, "label": self.label, "mode": self.mode, "complete": complete,
             "started": _iso(self.t_start_mono + self.offset), "written": _iso(time.time()),
             "duration_s": round(time.monotonic() - self.t_start_mono, 2),
             "clock": {"t_mono": "time.monotonic() seconds of the recording process (a frame: start of its grab)",
                       "wall_minus_mono": round(self.offset, 6),
                       "t_wall": "t_mono + wall_minus_mono = Unix seconds (time.time()); wall_iso is local time"},
             "video": {"codec": "".join(self.codec) or None, "fps": self.cfg["video"]["fps"] if self.video else 0,
                       "scale": self.cfg["video"]["scale"], "segment_s": self.cfg["video"]["segment_s"]},
             "stills_every_s": self.still_every,
             "cameras": {r: s.summary() for r, s in sorted(self.sinks.items())},
             "robot": None if self.robot is None else {
                 "file": "robot.jsonl", "polls_ok": self.robot.n_ok, "polls_failed": self.robot.n_err,
                 "last_error": self.robot.last_err, "read_only": "GET /KCL/show curpos, /MD/NUMREG.VA only"},
             "screens": None if self.screens is None else {"file": "screens.csv", "count": self.screens.n,
                                                           "off_reason": self.screens.failed},
             "snapshots": self.snaps, "calibration": self.calib, "notes": "NOTES.txt",
             "versions": versions(), "bytes": self.bytes(), "free_gb": round(S.free_gb(self.folder), 1)}
        tmp = os.path.join(self.folder, "manifest.json.tmp")
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(m, f, indent=1, default=str)
        os.replace(tmp, os.path.join(self.folder, "manifest.json"))
        return m

    def close(self) -> dict:
        if self.closed:
            return {}
        self.closed = True
        self._stop.set()
        if self.hk is not None:
            self.hk.join(5.0)
        for s in list(self.sinks.values()):
            s.close()
        if self.robot is not None:
            self.robot.close()
        if self.screens is not None:
            self.screens.close()
        self.event("stop", **{r: s.summary()["dropped"] for r, s in self.sinks.items()})
        m = self.write_manifest(complete=True)
        try:
            self._ev.close()
        except Exception:                             # noqa: BLE001
            pass
        try:
            os.remove(self.active_path)
        except OSError:
            pass
        return m


def active_sessions(root: Optional[str] = None, max_age_s: float = 5.0) -> list:
    """Sessions whose heartbeat (ACTIVE_<pid>.json) is fresh: someone is recording right now."""
    root = root or S.capture_root()
    out = []
    for n in os.listdir(root):
        if n.startswith("ACTIVE_") and n.endswith(".json"):
            try:
                with open(os.path.join(root, n), encoding="utf-8") as f:
                    d = json.load(f)
                if time.time() - float(d.get("wall", 0)) <= max_age_s:
                    out.append(d)
            except (OSError, ValueError):
                pass
    return out
