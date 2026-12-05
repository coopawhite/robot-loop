"""Live watch: the three webcams while the arm is about to move and while it moves (agent WATCH, collide/SPEC.md s3).

    lw = LiveWatch(cams, models_fn, s2r)          # cams: realcam.cameras.FreshCams (or anything with fresh_frames)
    lw.arm(p_from, p_to, caps_along, world)       # reference pictures, the robot's swept silhouette masked out
    lw.start()                                    # background thread; or call lw.poll() yourself
    ... link.move(...) ...                        # the runner's own blocking move
    ev = lw.tripped()                             # first "stop" event, or None
    lw.stop()

WHAT THIS CAN AND CANNOT DO (read this before relying on it)
  * Webcams are NOT a safety-rated device.  The deadman, T1 speed (<= 250 mm/s), the e-stop and the people at the
    robot stay the real protection.
  * It only REPORTS (collide.types.Event).  It never commands the robot and never writes a register.
  * The laptop cannot stop a move under way today (TOUCH2 has no skip condition; link.halt() only clears R[10]).
    So an event seen DURING a move ends the run only when that move has finished: the arm still travels the whole
    of the move it is on.  What it does prevent: the NEXT move starting (runner monitor() hook), and a move
    starting at all if something is already wrong between arm() and the send (wait_clear()).  Split long moves
    near people or towers so that one move is short.  Unstoppable travel:
        today                                         ~= the rest of the current move (up to all of it)
        with the SKIP draft (docs/COLLIDE_SKIP_DRAFT.md) ~= speed x (camera pipeline + detection + R[16] write + stop)
  * Detection latency, measured with fake cameras at 30 fps on this machine (tests_collide/test_monitor.py):
    a hand -> tripped() in about 70 ms; latency() estimates 100-120 ms (frame age + processing + 1.5 frame periods
    with confirm_frames = 2).  The real C920 pipeline (exposure, USB, MJPG decode) adds an unmeasured ~60-100 ms.
    At 100 mm/s that is about 15-25 mm of cup travel; at 250 mm/s about 40-55 mm.
  * Pole cameras A, B: anything new outside the robot's predicted swept silhouette (+ margin) inside the cell's
    region of interest (the TOUCH box + 50 mm, up to roi_h_mm): a hand, a brick dropped or falling off the tower, a
    brick or tower sliding / leaning by more than ~10 mm (15 px at 1920; at work_w 640.  At 480 only ~16 mm+).
    Light and shadow (flicker, exposure, the arm's own moving shadow) multiply the reference by a SMOOTH
    brightness field: that field is estimated and divided out, and only what it cannot explain (new pattern, new
    colour, or a brightness change beyond 0.25x..1.6x) counts.  Not seen: white-on-white with no edge or shadow,
    anything hidden behind the arm from that camera, anything smaller than min_blob_mm2 (~35 x 35 mm).
  * False alarms to expect on the real cell (fail-safe, but annoying): the air hoses where they hang outside the
    modelled capsules (camera B sees the red/yellow loop beside the ejector); people or things moving on the floor
    beside the trolley, because a single camera cannot tell "in the watched volume" from "behind it on the floor"
    (lower roi_h_mm or shrink roi_box to cut this down).
  * Camera trouble: no fresh frame for stale_s (lost, or the Windows queue stalled), frozen (identical frames),
    covered (dark / featureless, or most of the view changed at once), knocked (whole picture shifted more than
    knock_px, or the sheet markers moved / vanished).  Small pole sway (under knock_px) is measured each frame by
    phase correlation and compensated.
  * Wrist camera: its whole view changes during a move, so it is only watched for camera trouble, and during a
    straight descend (same XY, going down) for looming (collide.wrist.WristGuard.looming: something much closer
    than the target, or moving on its own).  It cannot judge sideways moves.
  * Frames are only trusted if their grab started at or after arm() (FrameReader / FreshCams time stamps); a camera
    with no such frame at arm() is reported camera_lost (stop) and not watched.
  * `world` is kept for the log only: anything new outside the arm's silhouette counts, planned or not, so a
    brick released by the cup must be released BETWEEN moves (it is: TOUCH2 switches the cup after arriving).
  * Threads: call arm() before start() (or between stop() and start()); poll() and arm() share a lock.
  * Cost: about 13-17 ms per pole frame at 640 wide on this machine (1920 wide: ~150 ms, too slow), plus an
    8 ms sheet-marker check every 0.25 s per pole camera; wrist looming ~35-70 ms per pair during descends only.
"""
from __future__ import annotations

import math
import threading
import time
from typing import Callable, Dict, List, Optional, Sequence

import cv2
import numpy as np

from .types import SHEET_Z_WORLD, Capsule, Event, World

POLES = ("A", "B")

DEFAULTS = {
    "work_w": 640,                 # working width for the pole cameras (1920 / 3): 13-17 ms a frame here; 480 is
    #                                about 8 ms but misses a brick sliding under ~15 mm (see the tests)
    "wrist_w": 240,                # working width for the wrist camera (looming)
    "fresh_timeout_s": 1.5,        # arm(): wait this long for a reference frame per camera
    "stale_s": 0.5,                # no fresh frame for this long -> stale_frames (stop)
    "frozen_n": 4,                 # this many bit-identical frames in a row -> stale_frames (frozen)
    "confirm_frames": 2,           # an intruder blob must show in this many frames in a row (or be big)
    "big_blob_mm2": 9000.0,        # ... or be at least this big on the sheet (~95 x 95 mm): stop at once
    "min_blob_mm2": 1200.0,        # smaller changes are ignored (~35 x 35 mm on the sheet)
    "group_mm": 30.0,              # changed pixels closer than this count as one thing
    "margin_mm": 30.0,             # added to every robot capsule radius (arm links, cup, legs, held brick)
    "tool_margin_mm": 80.0,        # added to the parts that carry hoses and cables (bar, ejector, webcam, wrist)
    "tool_words": ("bar", "eject", "camera", "cam", "hose", "valve", "link5", "link6", "wrist", "flange"),
    "margin_px": 4,                # at the working size
    "sweep_step_mm": 10.0,         # silhouette sampled every this many mm of cup travel
    "roi_box": {"x": [-560.0, 210.0], "y": [100.0, 795.0]},   # TOUCH box + 50 mm, robot XY
    "roi_h_mm": 450.0,             # watched volume reaches this high above the sheet
    "lum_thr": 0.20,               # change not explained by (reference x smooth brightness field), relative
    "chroma_thr": 0.045,           # change of normalised r,g chroma that counts
    "shade_sigma_px": 3.0,         # smoothness of a shadow / light change at the working size (soft edges)
    "shadow_lo": 0.25,             # a smooth brightness field outside shadow_lo..light_hi is a thing, not light
    "light_hi": 1.6,
    "knock_px": 6.0,               # full-res px: whole-picture shift above this = camera knocked (stop)
    "marker_period_s": 0.25,       # sheet-marker check per pole camera, at 960 wide (~5 ms)
    "marker_shift_px": 6.0,        # full-res px median marker shift vs arm() = camera moved
    "min_marker_frac": 0.5,        # fewer of the expected (not behind the arm) markers than this = markers gone
    "covered_frac": 0.45,          # this much of the watched area changed at once = covered / knocked
    "dark_mean": 18.0,             # mean grey below this = covered
    "flat_std": 6.0,               # grey std below this = covered (lens against something)
    "loom_gap_s": 0.15,            # looming compares wrist frames about this far apart
    "loom_on": True,
    "severity": {"intruder": "stop", "camera_lost": "stop", "stale_frames": "stop", "camera_moved": "stop",
                 "markers_gone": "stop", "camera_covered": "stop", "looming": "stop", "no_model": "stop",
                 "wrist_covered": "warn"},
}


def _cfg(cfg: Optional[dict]) -> dict:
    c = {k: (dict(v) if isinstance(v, dict) else v) for k, v in DEFAULTS.items()}
    for k, v in (cfg or {}).items():
        if isinstance(v, dict) and isinstance(c.get(k), dict):
            c[k].update(v)
        else:
            c[k] = v
    return c


# ------------------------------------------------------------------ geometry: WORLD capsules -> picture mask
def world_to_sheet(P: np.ndarray, s2r) -> np.ndarray:
    """N x 3 WORLD mm (robot X, Y, WORLD Z) -> N x 3 sheet frame (mm, z into the table)."""
    P = np.asarray(P, float).reshape(-1, 3)
    out = np.empty_like(P)
    for i, (X, Y, Z) in enumerate(P):
        sx, sy = s2r.to_sheet(X, Y)
        out[i] = (sx, sy, -(Z - SHEET_Z_WORLD))
    return out


def _cam_pts(Ps: np.ndarray, m: dict) -> np.ndarray:
    return (np.asarray(m["R"], float) @ Ps.T).T + np.asarray(m["t"], float).reshape(1, 3)


def _proj(Ps: np.ndarray, m: dict, K: np.ndarray):
    """Sheet points -> (px N x 2, depth N).  Points behind the camera get depth <= 0."""
    Pc = _cam_pts(Ps, m)
    z = Pc[:, 2]
    zz = np.where(z > 1.0, z, 1.0)
    uv = (K @ (Pc / zz[:, None]).T).T[:, :2]
    return uv, z


def draw_capsules(mask: np.ndarray, caps: Sequence[Capsule], m: dict, K: np.ndarray, s2r, margin_mm: float,
                  tool_margin_mm: float, tool_words: Sequence[str]) -> None:
    """Fill each capsule's projection (+ margin) into mask (uint8, 255)."""
    for c in caps:
        nm = (c.name or "").lower()
        r = float(c.r) + (tool_margin_mm if any(w in nm for w in tool_words) else margin_mm)
        p0, p1 = np.asarray(c.p0, float), np.asarray(c.p1, float)
        L = float(np.linalg.norm(p1 - p0))
        n = max(2, int(math.ceil(L / max(r, 5.0))) + 1)
        P = p0[None, :] + np.linspace(0.0, 1.0, n)[:, None] * (p1 - p0)[None, :]
        uv, z = _proj(world_to_sheet(P, s2r), m, K)
        f = float(K[0, 0])
        prev = None
        for (u, v), d in zip(uv, z):
            if d <= 1.0:
                prev = None
                continue
            rp = int(math.ceil(f * r / d))
            pt = (int(round(u)), int(round(v)))
            if abs(pt[0]) > 20000 or abs(pt[1]) > 20000:
                prev = None
                continue
            cv2.circle(mask, pt, rp, 255, -1)
            if prev is not None:
                cv2.line(mask, prev[0], pt, 255, 2 * min(prev[1], rp) + 1)
            prev = (pt, rp)


def roi_mask(shape, m: dict, K: np.ndarray, s2r, box: dict, h_top: float) -> np.ndarray:
    """The watched volume (robot XY box, sheet up to h_top) as seen by one camera."""
    xs, ys = box["x"], box["y"]
    P = []
    for X in xs:
        for Y in ys:
            for h in (0.0, h_top):
                sx, sy = s2r.to_sheet(X, Y)
                P.append((sx, sy, -h))
    uv, z = _proj(np.asarray(P, float), m, K)
    uv = uv[z > 1.0]
    mask = np.zeros(shape[:2], np.uint8)
    if len(uv) >= 3:
        hull = cv2.convexHull(np.clip(uv, -5000, 5000).astype(np.float32)).astype(np.int32)
        cv2.fillConvexPoly(mask, hull, 255)
    return mask


def px_per_mm(m: dict, K: np.ndarray, s2r=None) -> float:
    """Pixels per mm on the sheet near its centre, at this K (for blob size thresholds)."""
    P = np.array([[210.0, 148.0, 0.0], [220.0, 148.0, 0.0]])
    uv, _ = _proj(P, m, K)
    return float(np.linalg.norm(uv[1] - uv[0]) / 10.0)


# ------------------------------------------------------------------ per pole camera
class _Pole:
    def __init__(self, role: str, img: np.ndarray, t: float, model: Optional[dict], s2r, caps_along, n_s: int,
                 c: dict):
        self.role, self.c = role, c
        H0, W0 = img.shape[:2]
        self.full = (W0, H0)
        self.W = int(c["work_w"])
        self.H = int(round(H0 * self.W / W0))
        self.sc = self.W / W0
        self.model = model
        small = self._small(img)
        g = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).astype(np.float32)
        self.ref_g = g
        self.ref_b = cv2.GaussianBlur(g, (5, 5), 0)
        k3 = np.ones((3, 3), np.uint8)
        self.ref_max = cv2.dilate(self.ref_b, k3)
        self.ref_min = cv2.erode(self.ref_b, k3)
        self.ref_ch = self._chroma(small)
        self.ref_std = float(g.std())
        self.robot = np.zeros((self.H, self.W), np.uint8)
        self.roi = np.full((self.H, self.W), 255, np.uint8)
        self.ppm = None
        if model is not None and s2r is not None and caps_along is not None:
            K = np.asarray(model["K"], float).copy()
            K[:2] *= self.sc
            self.K = K
            for s in np.linspace(0.0, 1.0, n_s):
                draw_capsules(self.robot, caps_along(float(s)) or [], model, K, s2r, c["margin_mm"],
                              c["tool_margin_mm"], c["tool_words"])
            mp = int(c["margin_px"])
            if mp > 0:
                self.robot = cv2.dilate(self.robot, np.ones((2 * mp + 1, 2 * mp + 1), np.uint8))
            self.roi = roi_mask((self.H, self.W), model, K, s2r, c["roi_box"], float(c["roi_h_mm"]))
            self.ppm = px_per_mm(model, K)
        if not self.ppm:
            self.ppm = 1400.0 * self.sc / 900.0          # C920 estimate about 900 mm away
        self.watch = (self.roi > 0) & (self.robot == 0)
        self.watch_u8 = self.watch.astype(np.uint8)
        self.n_watch = max(1, int(self.watch.sum()))
        win = cv2.createHanningWindow((self.W, self.H), cv2.CV_32F)
        self.win = win * self.watch.astype(np.float32)
        self.ref_pc = (self.ref_b * self.win).astype(np.float32)
        self.min_area = float(c["min_blob_mm2"]) * self.ppm ** 2
        self.big_area = float(c["big_blob_mm2"]) * self.ppm ** 2
        self.prev_det = None
        self.prev_sig = None
        self.same_n = 0
        self.shift_n = 0
        self.cover_n = 0
        self.t_last = t
        self.last_marker_t = -1e9
        # reference markers (full-res px), only those not behind the arm's swept silhouette
        self.ref_mk = self._markers(img)
        self.exp_ids = [k for k, cn in self.ref_mk.items() if self._outside_robot(cn.mean(0))]

    def _small(self, img):
        return cv2.resize(img, (self.W, self.H), interpolation=cv2.INTER_AREA)

    @staticmethod
    def _chroma(small):
        f = small.astype(np.float32)
        s = f.sum(axis=2) + 30.0
        ch = np.dstack([f[..., 2] / s, f[..., 1] / s])
        return cv2.blur(ch, (5, 5))

    @staticmethod
    def _grad(b):
        gx = cv2.Sobel(b, cv2.CV_32F, 1, 0, ksize=3) / 8.0
        gy = cv2.Sobel(b, cv2.CV_32F, 0, 1, ksize=3) / 8.0
        return cv2.magnitude(gx, gy)

    def _markers(self, img) -> Dict[int, np.ndarray]:
        from realcam.sheet import detect_markers
        W0 = img.shape[1]
        s = 960.0 / W0
        sm = cv2.resize(img, (960, int(round(img.shape[0] * s))), interpolation=cv2.INTER_AREA) if W0 > 960 else img
        try:
            mk = detect_markers(sm)
        except cv2.error:
            return {}
        return {k: v / (s if W0 > 960 else 1.0) for k, v in mk.items()}

    def _outside_robot(self, uv_full) -> bool:
        u, v = int(uv_full[0] * self.sc), int(uv_full[1] * self.sc)
        if not (0 <= u < self.W and 0 <= v < self.H):
            return False
        return self.robot[v, u] == 0

    def process(self, img: np.ndarray, t: float) -> List[tuple]:
        """-> [(kind, text, data)] raw findings for this frame (debounce is here too)."""
        c = self.c
        out = []
        sig = img[::16, ::16].copy()
        if self.prev_sig is not None and sig.shape == self.prev_sig.shape and np.array_equal(sig, self.prev_sig):
            self.same_n += 1
        else:
            self.same_n = 0
        self.prev_sig = sig
        if self.same_n + 1 >= int(c["frozen_n"]):
            out.append(("stale_frames", f"camera {self.role} is frozen: {self.same_n + 1} identical pictures",
                        {"identical": self.same_n + 1}))
        small = self._small(img)
        g = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).astype(np.float32)
        mean, std = float(g.mean()), float(g.std())
        if mean < c["dark_mean"] or std < c["flat_std"] or std < 0.25 * self.ref_std:
            out.append(("camera_covered", f"camera {self.role} looks covered (brightness {mean:.0f}, "
                                          f"contrast {std:.0f})", {"mean": mean, "std": std}))
            return out
        b = cv2.GaussianBlur(g, (5, 5), 0)
        # whole-picture shift (pole sway / knock), measured on the watched part only
        (dx, dy), resp = cv2.phaseCorrelate(self.ref_pc, (b * self.win).astype(np.float32))
        shift_full = math.hypot(dx, dy) / self.sc
        data_shift = {"shift_px": round(shift_full, 2), "response": round(float(resp), 3)}
        if shift_full > c["knock_px"] and resp > 0.05:
            self.shift_n += 1
            if self.shift_n >= 2:
                out.append(("camera_moved", f"camera {self.role} moved: the picture shifted {shift_full:.0f} px",
                            data_shift))
            return out
        self.shift_n = 0
        ch = self._chroma(small)
        if abs(dx) > 0.3 or abs(dy) > 0.3:
            M = np.float32([[1, 0, -dx], [0, 1, -dy]])
            b = cv2.warpAffine(b, M, (self.W, self.H), borderMode=cv2.BORDER_REPLICATE)
            ch = cv2.warpAffine(ch, M, (self.W, self.H), borderMode=cv2.BORDER_REPLICATE)
        # global gain (exposure, flicker)
        wm = self.watch[::3, ::3]
        rb, cb = self.ref_b[::3, ::3][wm], b[::3, ::3][wm]
        gain = float(np.median(cb) / max(1.0, np.median(rb))) if rb.size > 50 else 1.0
        gain = min(3.0, max(0.33, gain))
        bn = b / gain
        # light and shadow (the arm's own shadow, flicker, a cloud) multiply the reference by a SMOOTH field; a
        # thing replaces the reference's pattern.  So: estimate the smooth field, and flag what it cannot explain.
        ratio = (bn + 10.0) / (self.ref_b + 10.0)
        sig = float(c["shade_sigma_px"])
        Rs = cv2.GaussianBlur(ratio, (0, 0), sig)
        lo = (self.ref_min + 10.0) * Rs - 10.0
        hi = (self.ref_max + 10.0) * Rs - 10.0
        dev = np.maximum(np.maximum(bn - hi, lo - bn), 0.0) / (self.ref_b * Rs + 25.0)
        dc = np.abs(ch - self.ref_ch).sum(axis=2)
        bright = (bn > 45.0) & (self.ref_b > 45.0)
        colour = (dc > c["chroma_thr"]) & bright
        extreme = (Rs < c["shadow_lo"]) | (Rs > c["light_hi"])
        obj = (dev > c["lum_thr"]) | colour | extreme
        obj &= self.watch
        m = obj.astype(np.uint8)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))   # no opening: a small slide leaves
        #                                                       # 1-2 px bands; grouping + min area remove specks
        m &= self.watch_u8
        frac = float(m.sum()) / self.n_watch
        if frac > c["covered_frac"]:
            self.cover_n += 1
            if self.cover_n >= 2:
                out.append(("camera_covered", f"camera {self.role}: {frac * 100:.0f} % of the picture changed at once "
                                              "(covered, knocked or the lights changed a lot)", {"changed_frac": frac}))
            self.prev_det = None
            return out
        self.cover_n = 0
        # changed pixels within group_mm of each other belong to one thing (a brick that slid changes only a thin
        # band at each end; together they count)
        gk = max(3, int(round(c["group_mm"] * self.ppm)) | 1)
        grp = cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (gk, gk)))
        n, lab = cv2.connectedComponents(grp, connectivity=8)
        det = np.zeros_like(m)
        blobs = []
        if n > 1:
            areas = np.bincount(lab[m > 0].ravel(), minlength=n)
            for i in np.nonzero(areas >= self.min_area)[0]:
                if i == 0:
                    continue
                a = float(areas[i])
                bm = (lab == i) & (m > 0)
                confirmed = a >= self.big_area or (self.prev_det is not None and bool((self.prev_det[bm]).any()))
                det[bm] = 1
                if confirmed:
                    ys, xs = np.nonzero(bm)
                    x, y, w, h = int(xs.min()), int(ys.min()), int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)
                    blobs.append({"bbox_px": [int(x / self.sc), int(y / self.sc), int(w / self.sc), int(h / self.sc)],
                                  "area_mm2": round(a / self.ppm ** 2),
                                  "centre_px": [round(float(xs.mean()) / self.sc), round(float(ys.mean()) / self.sc)]})
        self.prev_det = cv2.dilate(det, np.ones((7, 7), np.uint8)) if det.any() else None
        if blobs:
            big = max(blobs, key=lambda q: q["area_mm2"])
            out.append(("intruder", f"camera {self.role} sees something new near the arm's path "
                                    f"(about {big['area_mm2'] / 100:.0f} cm2 at pixel {big['centre_px']})",
                        {"blobs": blobs, "gain": round(gain, 3), **data_shift}))
        # sheet markers (slower, a few times a second)
        if t - self.last_marker_t >= c["marker_period_s"] and self.exp_ids:
            self.last_marker_t = t
            mk = self._markers(img)
            seen = [k for k in self.exp_ids if k in mk]
            if len(seen) < max(3, c["min_marker_frac"] * len(self.exp_ids)):
                out.append(("markers_gone", f"camera {self.role} sees only {len(seen)} of {len(self.exp_ids)} "
                                            "sheet markers it should see (covered or knocked)",
                            {"seen": len(seen), "expected": len(self.exp_ids)}))
            else:
                sh = float(np.median([np.linalg.norm(mk[k] - self.ref_mk[k], axis=1).mean() for k in seen]))
                if sh > c["marker_shift_px"]:
                    out.append(("camera_moved", f"camera {self.role}: the sheet markers moved {sh:.0f} px "
                                                "(pole bumped)", {"marker_shift_px": round(sh, 2)}))
        return out


# ------------------------------------------------------------------ the watcher
class LiveWatch:
    """Watches A, B (and the wrist for camera trouble / looming) between arm() and the end of a move.

    cams: realcam.cameras.FreshCams, or anything with .readers {role: FrameReader-like} or
          .fresh_frames(after, timeout) -> ({role: img}, {role: {"fresh": bool, "after_s": s}}).
    models_fn(frames) -> {role: {"K", "dist", "R", "t"}} for the pole cameras (realcam.cameras.cam_models).
    s2r: realcam.calib.Sheet2Robot.
    Events are collide.types.Event; `severity` "stop" means: do not send the next move / end the run.
    """

    def __init__(self, cams, models_fn, s2r, cfg=None):
        self.cams, self.models_fn, self.s2r = cams, models_fn, s2r
        self.c = _cfg(cfg)
        self.lock = threading.RLock()                 # events
        self._plock = threading.RLock()               # processing (arm / poll): one at a time
        self.poles: Dict[str, _Pole] = {}
        self.events: List[Event] = []
        self._new: List[Event] = []
        self._seen = set()
        self._trip: Optional[Event] = None
        self.t_arm: Optional[float] = None
        self.last_t: Dict[str, float] = {}
        self.stats: Dict[str, dict] = {}
        self.roles: List[str] = []
        self.descend = False
        self.wrist_guard = None
        self.wrist_hist: List[tuple] = []
        self.wrist_sig = None
        self.wrist_same = 0
        self._th = None
        self._stop = threading.Event()
        self.armed = False

    # ---------------------------------------------------------------- frames
    def _readers(self):
        return getattr(self.cams, "readers", None)

    def _new_frames(self) -> Dict[str, tuple]:
        """Non-blocking: {role: (img, t)} newer than both arm() and the last one used."""
        out = {}
        rds = self._readers()
        if rds is not None:
            for r, rd in rds.items():
                after = max(self.t_arm, self.last_t.get(r, -1e18) + 1e-6)
                rd.request(after)
                with rd.cond:
                    f, t = rd.frame, rd.t
                if f is not None and t is not None and t >= after:
                    out[r] = (f, t)
            return out
        frames, info = self.cams.fresh_frames(after=self.t_arm, timeout=0.0)
        for r, f in frames.items():
            t = self.t_arm + float(info.get(r, {}).get("after_s", 0.0))
            if f is not None and t > self.last_t.get(r, -1e18):
                out[r] = (f, t)
        return out

    def _emit(self, kind: str, cam: str, text: str, data: Optional[dict] = None, t: Optional[float] = None):
        sev = self.c["severity"].get(kind, "stop")
        key = (kind, cam)
        with self.lock:
            if key in self._seen:
                return
            self._seen.add(key)
            ev = Event(kind=kind, cam=cam, severity=sev, text=text, t=time.monotonic() if t is None else t,
                       data=dict(data or {}, since_arm_s=round((time.monotonic()) - (self.t_arm or 0.0), 3)))
            self.events.append(ev)
            self._new.append(ev)
            if sev == "stop" and self._trip is None:
                self._trip = ev

    # ---------------------------------------------------------------- API
    def arm(self, p_from, p_to, caps_along: Callable[[float], List[Capsule]], world: World) -> None:
        """Take reference pictures (only frames grabbed after this call) and mask the robot's swept silhouette.
        Blocks for about one frame period (up to fresh_timeout_s if a camera is slow).  Clears earlier events."""
        with self._plock:
            self._arm(p_from, p_to, caps_along, world)

    def _arm(self, p_from, p_to, caps_along, world) -> None:
        c = self.c
        self.armed = False
        with self.lock:
            self.events, self._new, self._seen, self._trip = [], [], set(), None
            self.poles, self.last_t, self.stats = {}, {}, {}
            self.wrist_hist, self.wrist_sig, self.wrist_same = [], None, 0
        self.t_arm = time.monotonic()
        self.p_from, self.p_to, self.world = list(p_from), list(p_to), world
        dxy = math.hypot(p_to[0] - p_from[0], p_to[1] - p_from[1])
        self.descend = dxy < 3.0 and p_to[2] < p_from[2] - 5.0
        L = math.dist(p_from[:3], p_to[:3])
        n_s = int(min(61, max(2, math.ceil(L / c["sweep_step_mm"]) + 1)))
        frames, info = self.cams.fresh_frames(after=self.t_arm, timeout=c["fresh_timeout_s"])
        self.roles = list(getattr(self.cams, "readers", {}) or frames.keys()) or list(frames.keys())
        for r in set(self.roles) | set(info):
            if r not in frames or frames[r] is None:
                self._emit("camera_lost", r, f"camera {r} gave no fresh picture when the move was armed",
                           {"info": info.get(r)})
        pole_frames = {r: f for r, f in frames.items() if r in POLES and f is not None}
        models = {}
        if pole_frames:
            try:
                models = self.models_fn(pole_frames) or {}
            except (Exception, SystemExit) as e:            # noqa: BLE001
                self._emit("no_model", "A", f"camera models failed: {e}")
        for r, f in pole_frames.items():
            m = models.get(r)
            if m is None or self.s2r is None:
                self._emit("no_model", r, f"camera {r} has no pose / sheet map: cannot mask the arm, not watching it")
                continue
            ta = self.t_arm + float((info.get(r) or {}).get("after_s", 0.0))
            self.poles[r] = _Pole(r, f, ta, m, self.s2r, caps_along, n_s, c)
            self.last_t[r] = ta
            self.stats[r] = {"age_ms": [], "proc_ms": [], "t": [ta]}
        if "wrist" in frames and frames["wrist"] is not None:
            ta = self.t_arm + float((info.get("wrist") or {}).get("after_s", 0.0))
            self.last_t["wrist"] = ta
            self.stats["wrist"] = {"age_ms": [], "proc_ms": [], "t": [ta]}
            self.wrist_hist = [(self._wsmall(frames["wrist"]), ta)]
            if self.descend and c["loom_on"] and self.wrist_guard is None:
                self.wrist_guard = c.get("wrist_guard")
                if self.wrist_guard is None:
                    from .wrist import WristGuard          # lazy: only needed for a descend
                    self.wrist_guard = WristGuard()
        self.armed = True

    def _wsmall(self, img):
        W = int(self.c["wrist_w"])
        return cv2.resize(img, (W, int(round(img.shape[0] * W / img.shape[1]))), interpolation=cv2.INTER_AREA)

    def process(self, role: str, img: np.ndarray, t: float) -> None:
        """One new frame from one camera (poll() calls this; tests may call it directly)."""
        t0 = time.monotonic()
        st = self.stats.setdefault(role, {"age_ms": [], "proc_ms": [], "t": []})
        if role in self.poles:
            for kind, text, data in self.poles[role].process(img, t):
                self._emit(kind, role, text, data, t)
        elif role == "wrist":
            sig = img[::16, ::16].copy()
            if self.wrist_sig is not None and sig.shape == self.wrist_sig.shape and np.array_equal(sig, self.wrist_sig):
                self.wrist_same += 1
            else:
                self.wrist_same = 0
            self.wrist_sig = sig
            if self.wrist_same + 1 >= int(self.c["frozen_n"]):
                self._emit("stale_frames", role, f"wrist camera is frozen: {self.wrist_same + 1} identical pictures",
                           {"identical": self.wrist_same + 1}, t)
            g = img[::8, ::8]
            if float(g.mean()) < self.c["dark_mean"] or float(g.std()) < self.c["flat_std"]:
                self._emit("wrist_covered", role, "wrist camera looks covered or dark", {"mean": float(g.mean())}, t)
            if self.descend and self.wrist_guard is not None:
                small = self._wsmall(img)
                old = [h for h in self.wrist_hist if t - h[1] >= self.c["loom_gap_s"]]
                if old:
                    res = self.wrist_guard.looming(old[-1][0], small)
                    if not res.get("ok", True):
                        self._emit("looming", role, "wrist camera: " + res.get("reason", "something close"), res, t)
                self.wrist_hist = [h for h in self.wrist_hist if t - h[1] < 1.0] + [(small, t)]
        now = time.monotonic()
        st["age_ms"].append((now - t) * 1000.0)
        st["proc_ms"].append((now - t0) * 1000.0)
        st["t"].append(t)
        for k in ("age_ms", "proc_ms", "t"):
            if len(st[k]) > 300:
                del st[k][:-300]
        self.last_t[role] = t

    def poll(self) -> List[Event]:
        """Non-blocking: process the frames that arrived since the last poll; return the NEW events.
        Also raises stale_frames for a camera with nothing fresh for stale_s."""
        with self._plock:
            if not self.armed:
                return []
            got = self._new_frames()
            for r, (f, t) in got.items():
                try:
                    self.process(r, f, t)
                except cv2.error as e:
                    self._emit("camera_lost", r, f"camera {r}: picture could not be processed ({e})")
            now = time.monotonic()
            for r in set(self.roles) | set(self.last_t):
                lt = self.last_t.get(r, self.t_arm)
                if now - lt > self.c["stale_s"]:
                    self._emit("stale_frames", r, f"camera {r}: no new picture for {now - lt:.1f} s",
                               {"age_s": round(now - lt, 3)})
        with self.lock:
            new, self._new = self._new, []
        return new

    def wait_clear(self, seconds: float = 0.3) -> List[Event]:
        """Watch for `seconds` after arm() before the move is sent; returns all events so far (empty = clear)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.poll()
            time.sleep(0.005)
        self.poll()
        with self.lock:
            return list(self.events)

    def _loop(self, period: float):
        while not self._stop.is_set():
            try:
                self.poll()
            except Exception as e:                       # noqa: BLE001 -- a watcher crash must fail closed
                self._emit("camera_lost", "A", f"live watch error: {type(e).__name__}: {e}")
            self._stop.wait(period)

    def start(self, period: float = 0.005) -> None:
        if self._th is not None and self._th.is_alive():
            return
        self._stop.clear()
        self._th = threading.Thread(target=self._loop, args=(period,), name="livewatch", daemon=True)
        self._th.start()

    def stop(self) -> None:
        self._stop.set()
        if self._th is not None:
            self._th.join(2.0)
        self._th = None

    def tripped(self) -> Optional[Event]:
        with self.lock:
            return self._trip

    def all_events(self) -> List[Event]:
        with self.lock:
            return list(self.events)

    def latency(self) -> dict:
        """Per camera: median frame age when processed, processing time, frame rate, and the estimated time from
        something appearing to the event (age + processing + (confirm_frames - 1) frame periods + 1/2 period),
        with the cup travel that means at 100 and 250 mm/s."""
        out = {}
        with self.lock:
            for r, st in self.stats.items():
                if not st["proc_ms"]:
                    out[r] = {"frames": 0}
                    continue
                ts = np.asarray(st["t"], float)
                per = float(np.median(np.diff(ts))) if len(ts) > 2 else float("nan")
                age, proc = float(np.median(st["age_ms"])), float(np.median(st["proc_ms"]))
                conf = int(self.c["confirm_frames"]) if r in POLES else 1
                det = age + proc + (conf - 1 + 0.5) * per * 1000.0 if per == per else float("nan")
                out[r] = {"frames": len(st["proc_ms"]), "frame_age_ms": round(age, 1),
                          "proc_ms": round(proc, 1), "proc_ms_max": round(float(np.max(st["proc_ms"])), 1),
                          "fps": round(1.0 / per, 1) if per and per == per and per > 0 else None,
                          "detect_ms_est": round(det, 0) if det == det else None,
                          "travel_mm_at_100": round(det * 0.1, 1) if det == det else None,
                          "travel_mm_at_250": round(det * 0.25, 1) if det == det else None}
        return out
