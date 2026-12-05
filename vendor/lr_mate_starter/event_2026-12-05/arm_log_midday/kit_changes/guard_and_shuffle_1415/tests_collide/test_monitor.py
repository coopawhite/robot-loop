"""Tests for collide/monitor.py (LiveWatch) with fake cameras and synthetic frame sequences built from the REAL
pole pictures runs/realcam/find_20261205_105346/{A,B}_raw.jpg (arm in view, cubes on the sheet), each frame
re-encoded as JPEG (the C920s stream MJPG) with sensor noise.

Benign (must NOT stop): noise only, 10 % brighter / darker, flicker, a moving soft shadow beside the arm, the arm
itself moving inside its predicted silhouette, slight pole sway (1-2 px).
Events (must stop): a hand coming in, a brick dropped on the sheet, a brick on the sheet sliding (tower leaning),
camera frozen, covered, knocked (12 px shift), stalled (no frames).

The arm's silhouette comes from hand-made capsules (estimated pose: cup on the green cube, sheet (246, 124),
robot (-225, 415), h 60); collide.model is NOT imported.

Run:  python -m pytest tests_collide/test_monitor.py -q -s     (-s prints the counts and timings)
"""
from __future__ import annotations

import json
import math
import os
import sys
import threading
import time

import cv2
import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from collide.monitor import LiveWatch, draw_capsules  # noqa: E402
from collide.types import Capsule, World  # noqa: E402
from realcam.calib import Sheet2Robot  # noqa: E402
from realcam.cameras import cam_models  # noqa: E402

RUN = os.path.join(ROOT, "runs", "realcam", "find_20261205_105346")
S2R = Sheet2Robot(json.load(open(os.path.join(ROOT, "realcam", "sheet2robot.json"))))
REAL = {r: cv2.imread(os.path.join(RUN, f"{r}_raw.jpg")) for r in ("A", "B")}
CUP = (-225.4, 415.3, 60.0)                      # where the cup is in these pictures (estimated, see docstring)


def arm_caps(x=CUP[0], y=CUP[1], h=CUP[2]):
    """Rough LR Mate silhouette for a cup at (x, y, h): WORLD mm (Z = -325 + h)."""
    Z = -325.0 + h
    F = Z + 250.3
    W = np.array([x, y, F + 90.0])
    E = np.array([x * 0.45, y * 0.45, 330.0])
    return [Capsule(np.array([x, y, Z]), np.array([x, y, F]), 40.0, "tool_cup"),
            Capsule(np.array([x - 75, y + 30, F - 66]), np.array([x + 75, y - 30, F - 66]), 30.0, "tool_bar"),
            Capsule(np.array([x, y, F]), W, 60.0, "link6"),
            Capsule(W, E, 65.0, "link3"),
            Capsule(E, np.array([0.0, 0.0, 0.0]), 75.0, "link2"),
            Capsule(np.array([0.0, 0.0, -330.0]), np.array([0.0, 0.0, 0.0]), 130.0, "link1")]


def caps_along(p_from, p_to):
    def f(s):
        x = p_from[0] + s * (p_to[0] - p_from[0])
        y = p_from[1] + s * (p_to[1] - p_from[1])
        h = p_from[2] + s * (p_to[2] - p_from[2])
        return arm_caps(x, y, h)
    return f


P_FROM = [CUP[0], CUP[1], 60.0, 0.0]
P_TO = [CUP[0], CUP[1], 160.0, 0.0]               # a straight rise of 100 mm (1 s at 100 mm/s)


_MODELS = {}


def models_fn(frames):
    """cam_models(relocate=True) on the real pictures, solved once per camera (the synthetic frames are the same
    view: re-solving each time only slows the tests down)."""
    for r in frames:
        if r not in _MODELS:
            _MODELS[r] = cam_models({r: REAL[r]}, relocate=True)[r]
    return {r: _MODELS[r] for r in frames}


def jpeg(img, q=85):
    ok, b = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])
    return cv2.imdecode(b, cv2.IMREAD_COLOR)


def noisy(img, rng, gain=1.0, sigma=2.0):
    f = img.astype(np.float32) * gain + rng.normal(0, sigma, img.shape).astype(np.float32)
    return jpeg(np.clip(f, 0, 255).astype(np.uint8))


# ------------------------------------------------------------------ fake cameras
class FakeCams:
    """FreshCams-like: fresh_frames(after, timeout) returns the given frames stamped now."""

    def __init__(self, frames):
        self.frames = frames

    def fresh_frames(self, after=None, timeout=1.5):
        return dict(self.frames), {r: {"fresh": True, "after_s": 0.01} for r in self.frames}


class FakeReader:
    """FrameReader-like, fed by a thread at `fps` from gen(role, n) -> image or None (None = no frame)."""

    def __init__(self, role, gen, fps=30.0):
        self.role, self.gen, self.period = role, gen, 1.0 / fps
        self.cond = threading.Condition()
        self.frame, self.t, self.n, self.want, self.err = None, None, 0, None, None
        self._stop = False
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        k = 0
        while not self._stop:
            t0 = time.monotonic()
            f = self.gen(self.role, k)
            k += 1
            if f is not None:
                with self.cond:
                    self.frame, self.t, self.n = f, t0, self.n + 1
                    self.cond.notify_all()
            time.sleep(max(0.0, self.period - (time.monotonic() - t0)))

    def request(self, after):
        pass

    def frame_after(self, after, timeout):
        end = time.monotonic() + timeout
        with self.cond:
            while not (self.frame is not None and self.t >= after):
                left = end - time.monotonic()
                if left <= 0:
                    return None, self.t
                self.cond.wait(left)
            return self.frame, self.t

    def stop(self):
        self._stop = True
        self.th.join(1.0)


class FakeFreshCams:
    def __init__(self, gen, roles=("A", "B"), fps=30.0):
        self.readers = {r: FakeReader(r, gen, fps) for r in roles}

    def fresh_frames(self, after=None, timeout=1.5):
        after = time.monotonic() if after is None else after
        fr, info = {}, {}
        for r, rd in self.readers.items():
            f, t = rd.frame_after(after, timeout)
            if f is not None:
                fr[r], info[r] = f, {"fresh": True, "after_s": round(t - after, 3)}
            else:
                info[r] = {"fresh": False}
        return fr, info

    def close(self):
        for rd in self.readers.values():
            rd.stop()


# ------------------------------------------------------------------ helpers to make frames
_robot_masks = {}


def robot_mask(role):
    """Full-res mask of the arm's predicted swept silhouette (same capsules, margins as LiveWatch's defaults)."""
    if role not in _robot_masks:
        m = models_fn({role: REAL[role]})[role]
        mk = np.zeros(REAL[role].shape[:2], np.uint8)
        fn = caps_along(P_FROM, P_TO)
        for s in np.linspace(0, 1, 11):
            draw_capsules(mk, fn(s), m, np.asarray(m["K"], float), S2R, 30.0, 80.0,
                          ("bar", "eject", "camera", "cam", "hose", "valve", "link5", "link6", "wrist", "flange"))
        _robot_masks[role] = cv2.dilate(mk, np.ones((41, 41), np.uint8))
    return _robot_masks[role]


def sheet_spot(role, rng, avoid_px=60):
    """A random pixel on the sheet / plate, outside the arm's silhouette (+ avoid_px)."""
    m = models_fn({role: REAL[role]})[role]
    from realcam.geometry import project
    mk = cv2.dilate(robot_mask(role), np.ones((2 * avoid_px + 1, 2 * avoid_px + 1), np.uint8))
    for _ in range(200):
        p = [float(rng.uniform(20, 400)), float(rng.uniform(20, 280)), 0.0]
        uv = project([p], m["K"], m["dist"], m["R"], m["t"])[0]
        u, v = int(uv[0]), int(uv[1])
        if 150 < u < 1770 and 150 < v < 930 and mk[v, u] == 0:
            return np.array([u, v], float)
    raise RuntimeError("no free spot")


def draw_hand(img, centre, px_mm, angle_deg, frac=1.0, seed=0):
    """A skin-coloured hand (palm 90 x 100 mm + fingers); frac < 1 = only part of it in yet (coming in)."""
    rng = np.random.default_rng(seed)
    msk = np.zeros(img.shape[:2], np.uint8)
    a = math.radians(angle_deg)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    c = np.asarray(centre, float) + (1.0 - frac) * (np.array([0.0, 170.0]) * px_mm) @ R.T
    cv2.ellipse(msk, (int(c[0]), int(c[1])), (int(45 * px_mm), int(50 * px_mm)), angle_deg, 0, 360, 1, -1)
    for k in range(4):
        p0 = (np.array([-27 + 18 * k, -45.0]) * px_mm) @ R.T + c
        p1 = (np.array([-27 + 18 * k, -120.0]) * px_mm) @ R.T + c
        cv2.line(msk, tuple(int(v) for v in p0), tuple(int(v) for v in p1), 1, max(2, int(16 * px_mm)))
    # the arm the hand is on
    cv2.line(msk, tuple(int(v) for v in c), tuple(int(v) for v in c + (np.array([0.0, 400.0]) * px_mm) @ R.T), 1,
             int(70 * px_mm))
    skin = np.zeros(img.shape, np.float32)
    skin[:] = (110, 140, 190)
    skin += cv2.GaussianBlur(rng.normal(0, 15, img.shape[:2]).astype(np.float32), (0, 0), 4)[..., None]
    out = img.copy()
    out[msk > 0] = np.clip(skin[msk > 0], 0, 255).astype(np.uint8)
    return out


def brick_patch():
    """The real tall khaki 2x4 brick from A_raw (with a little of the plate round it)."""
    A = REAL["A"]
    p = A[300:540, 720:975].copy()
    m = np.zeros(p.shape[:2], np.uint8)
    hsv = cv2.cvtColor(p, cv2.COLOR_BGR2HSV)
    m[(hsv[..., 1] > 40) & (hsv[..., 0] < 35) & (hsv[..., 2] > 25)] = 1
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    j = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    return p, (lab == j)


def paste(img, patch, mask, centre, scale=1.0):
    if scale != 1.0:
        patch = cv2.resize(patch, None, fx=scale, fy=scale)
        mask = cv2.resize(mask.astype(np.uint8), None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST) > 0
    h, w = mask.shape
    x0, y0 = int(centre[0] - w / 2), int(centre[1] - h / 2)
    out = img.copy()
    roi = out[y0:y0 + h, x0:x0 + w]
    roi[mask] = patch[mask]
    return out


def shadow(img, centre, axes, strength=0.38, sigma=12.0, angle=20.0):
    """A soft dark ellipse (the arm's shadow): multiplies brightness, colour unchanged."""
    m = np.zeros(img.shape[:2], np.float32)
    cv2.ellipse(m, (int(centre[0]), int(centre[1])), (int(axes[0]), int(axes[1])), angle, 0, 360, 1.0, -1)
    m = cv2.GaussianBlur(m, (0, 0), sigma)
    return np.clip(img.astype(np.float32) * (1.0 - strength * m[..., None]), 0, 255).astype(np.uint8)


def shift(img, dx, dy):
    M = np.float32([[1, 0, dx], [0, 1, dy]])
    return cv2.warpAffine(img, M, (img.shape[1], img.shape[0]), borderMode=cv2.BORDER_REPLICATE)


def arm_moved(img, role, dx):
    """The arm moved: inside its predicted silhouette only, the picture is replaced by a shifted copy."""
    m = robot_mask(role) > 0
    m = cv2.erode(m.astype(np.uint8), np.ones((81, 81), np.uint8)) > 0       # stay well inside the silhouette
    sh = shift(img, dx, -dx / 2)
    out = img.copy()
    out[m] = sh[m]
    return out


def new_watch(cfg=None):
    lw = LiveWatch(FakeCams({r: jpeg(REAL[r]) for r in ("A", "B")}), models_fn, S2R, cfg)
    lw.arm(P_FROM, P_TO, caps_along(P_FROM, P_TO), World())
    assert set(lw.poles) == {"A", "B"}, lw.all_events()
    return lw


def run_seq(lw, frames_by_role, t0=None, dt=1 / 30):
    """Feed frames (list per role, same length) at 30 fps; returns (stop events, frame index of the first stop)."""
    t0 = (lw.t_arm + 0.05) if t0 is None else t0
    n = len(next(iter(frames_by_role.values())))
    first = None
    for k in range(n):
        for r, fr in frames_by_role.items():
            lw.process(r, fr[k], t0 + k * dt)
        if first is None and lw.tripped() is not None:
            first = k
    return [e for e in lw.all_events() if e.severity == "stop"], first


# ------------------------------------------------------------------ tests
def test_mask_overlay_saved():
    """Writes runs/collide/watch_mask_{A,B}.jpg: the watched area (green) and the masked arm (red), to check by eye."""
    lw = new_watch()
    os.makedirs(os.path.join(ROOT, "runs", "collide"), exist_ok=True)
    for r, p in lw.poles.items():
        small = cv2.resize(REAL[r], (p.W, p.H), interpolation=cv2.INTER_AREA)
        o = small.copy()
        o[p.robot > 0] = (0.5 * o[p.robot > 0] + [0, 0, 120]).astype(np.uint8)
        o[p.watch] = (0.75 * o[p.watch] + [0, 50, 0]).astype(np.uint8)
        cv2.imwrite(os.path.join(ROOT, "runs", "collide", f"watch_mask_{r}.jpg"), o)
        frac = float(p.watch.mean())
        print(f"\n{r}: watched {frac * 100:.0f} % of the picture, {len(p.exp_ids)} sheet markers expected, "
              f"{p.ppm:.2f} px/mm at {p.W} px wide")
        assert 0.2 < frac < 0.95
        assert len(p.exp_ids) >= 6


def test_reference_frames_quiet():
    lw = new_watch()
    rng = np.random.default_rng(0)
    ev, _ = run_seq(lw, {r: [noisy(REAL[r], rng) for _ in range(10)] for r in ("A", "B")})
    assert not ev, [e.text for e in ev]


BENIGN = ("noise only", "10 % brighter", "10 % darker", "flicker 5 %", "moving soft shadow", "moving sharper shadow",
          "arm moving inside its silhouette", "pole sway 1-2 px")
EVENTS = ("hand coming in", "brick dropped", "brick sliding 15 px (tower leaning)", "camera covered",
          "camera knocked 12 px", "camera frozen")


def _benign(name, role, k, rng, n=14):
    base = REAL[role]
    out = []
    spot = sheet_spot(role, rng, avoid_px=0)
    rm = np.argwhere(robot_mask(role) > 0)
    edge = rm[rng.integers(len(rm))][::-1].astype(float)              # a point of the arm's silhouette
    for i in range(n):
        if name == "noise only":
            f = noisy(base, rng)
        elif name == "10 % brighter":
            f = noisy(base, rng, 1.0 + 0.1 * min(1.0, i / 3))
        elif name == "10 % darker":
            f = noisy(base, rng, 1.0 - 0.1 * min(1.0, i / 3))
        elif name == "flicker 5 %":
            f = noisy(base, rng, 1.05 if i % 2 else 0.95)
        elif name in ("moving soft shadow", "moving sharper shadow"):
            c = edge + (spot - edge) * (i / n) * 0.6
            f = noisy(shadow(base, c, (170, 70), 0.4, 14.0 if "soft" in name else 6.0), rng)
        elif name == "arm moving inside its silhouette":
            f = noisy(arm_moved(base, role, 4.0 * i), rng)
        else:
            f = noisy(shift(base, 1.5 * math.sin(i / 2.0), 1.0 * math.cos(i / 3.0)), rng)
        out.append(f)
    return out


def _event(name, role, rng, n=10):
    """(frames, onset index)."""
    base = REAL[role]
    pre = [noisy(base, rng) for _ in range(3)]
    post = []
    spot = sheet_spot(role, rng)
    bp, bm = brick_patch()
    ppm = 1.6                                                         # full-res px per mm on the sheet (~870 mm away)
    for i in range(n):
        if name == "hand coming in":
            f = draw_hand(base, spot, ppm, float(rng.uniform(-60, 60)), frac=min(1.0, 0.4 + 0.3 * i), seed=i)
        elif name == "brick dropped":
            f = paste(base, bp, bm, spot, scale=0.9)
        elif name.startswith("brick sliding"):
            b0 = paste(base, bp, bm, spot, scale=0.9)
            pre = [noisy(b0, rng) for _ in range(3)]
            f = paste(base, bp, bm, spot + [15.0 * min(1, (i + 1) / 2), 0.0], scale=0.9)
        elif name == "camera covered":
            f = (base * 0.04).astype(np.uint8) + 5
        elif name == "camera knocked 12 px":
            f = shift(base, 12.0, -6.0)
        else:
            f = None
        post.append(noisy(f, rng) if f is not None else None)
    if name == "camera frozen":
        fz = pre[-1]
        post = [fz] * n
    if name.startswith("brick sliding"):
        return pre, post
    return pre, post


def test_benign_and_events_counts():
    rng = np.random.default_rng(11)
    table = {}
    times = []
    first_frames = {}
    for name in BENIGN:
        for role in ("A", "B"):
            for k in range(3):
                lw = new_watch()
                ev, _ = run_seq(lw, {role: _benign(name, role, k, rng)})
                times += lw.stats[role]["proc_ms"]
                t = table.setdefault(name, [0, 0, True])
                t[1] += 1
                if ev:
                    t[0] += 1
                    print("   false alarm:", name, role, [e.text for e in ev][:2])
    want = {"hand coming in": "intruder", "brick dropped": "intruder", "brick sliding 15 px (tower leaning)": "intruder",
            "camera covered": "camera_covered", "camera knocked 12 px": "camera_moved", "camera frozen": "stale_frames"}
    for name in EVENTS:
        for role in ("A", "B"):
            for k in range(3 if name.startswith("camera") else 5):
                pre, post = _event(name, role, rng)
                if name.startswith("brick sliding"):
                    lw = LiveWatch(FakeCams({role: pre[0]}), models_fn, S2R)
                    lw.arm(P_FROM, P_TO, caps_along(P_FROM, P_TO), World())
                else:
                    lw = new_watch()
                ev, first = run_seq(lw, {role: pre + post})
                times += lw.stats[role]["proc_ms"]
                t = table.setdefault(name, [0, 0, False])
                t[1] += 1
                kinds = {e.kind for e in ev}
                pre_ev = first is not None and first < len(pre)
                if want[name] not in kinds and not (name == "camera covered" and kinds & {"camera_covered", "markers_gone"}):
                    t[0] += 1
                    print("   miss:", name, role, [(e.kind, e.text) for e in ev][:2])
                elif pre_ev:
                    t[0] += 1
                    print("   tripped before the event:", name, role)
                else:
                    first_frames.setdefault(name, []).append(first - len(pre) + 1)
    print("\nLiveWatch on real A/B pictures, JPEG + noise, default 640 px working width:")
    for name, (bad, n, good) in table.items():
        lat = first_frames.get(name)
        print(f"  {name:38s} {'false alarms' if good else 'misses':12s} {bad}/{n}"
              + (f"   stopped after {min(lat)}-{max(lat)} frames" if lat else ""))
    print(f"  processing per pole frame: median {np.median(times):.1f} ms, 95th pct {np.percentile(times, 95):.1f} ms")
    fa = sum(v[0] for v in table.values() if v[2])
    miss = sum(v[0] for v in table.values() if not v[2])
    assert fa <= 1, f"{fa} false alarms"
    assert miss <= 1, f"{miss} misses"


def test_processing_time_full_vs_working():
    rng = np.random.default_rng(3)
    out = {}
    for w in (1920, 960, 640, 480):
        lw = new_watch({"work_w": w, "marker_period_s": 1e9})
        fr = [noisy(REAL["A"], rng) for _ in range(8)]
        t0 = time.perf_counter()
        for k, f in enumerate(fr):
            lw.process("A", f, lw.t_arm + 0.05 + k / 30)
        out[w] = (time.perf_counter() - t0) * 1000 / len(fr)
    lw = new_watch()
    p = lw.poles["A"]
    t0 = time.perf_counter()
    for _ in range(5):
        p._markers(REAL["A"])
    mk_ms = (time.perf_counter() - t0) * 1000 / 5
    print("\nms per pole frame (1920x1080 in, marker check off): "
          + ", ".join(f"{w} wide {v:.1f}" for w, v in out.items()) + f"; sheet-marker check {mk_ms:.1f} ms (960 wide, "
          f"every 0.25 s)")
    assert out[480] < 60


def test_threaded_latency_and_stall():
    """Background thread, fake readers at 30 fps: a hand appears at a known moment; measure time to tripped()."""
    rng = np.random.default_rng(5)
    state = {"hand_at": None, "stall_B": False}
    spot = sheet_spot("A", rng)
    hand = noisy(draw_hand(REAL["A"], spot, 1.6, 10.0), rng)
    plain = {r: [noisy(REAL[r], rng) for _ in range(6)] for r in ("A", "B")}

    def gen(role, k):
        if role == "B" and state["stall_B"]:
            return None
        if role == "A" and state["hand_at"] is not None:
            return hand
        return plain[role][k % 6]

    cams = FakeFreshCams(gen)
    try:
        lw = LiveWatch(cams, models_fn, S2R)
        lw.arm(P_FROM, P_TO, caps_along(P_FROM, P_TO), World())
        lw.start()
        time.sleep(0.6)
        assert lw.tripped() is None, lw.tripped()
        state["hand_at"] = time.monotonic()
        while lw.tripped() is None and time.monotonic() - state["hand_at"] < 2.0:
            time.sleep(0.002)
        ev = lw.tripped()
        lat_ms = (time.monotonic() - state["hand_at"]) * 1000
        rep = lw.latency()
        lw.stop()
        print(f"\nthreaded, 2 fake cameras at 30 fps: hand -> tripped() in {lat_ms:.0f} ms ({ev.kind if ev else None}); "
              f"latency(): " + "; ".join(f"{r}: age {v.get('frame_age_ms')} ms, proc {v.get('proc_ms')} ms, "
                                         f"{v.get('fps')} fps, est {v.get('detect_ms_est')} ms"
                                         for r, v in rep.items()))
        assert ev is not None and ev.kind == "intruder" and lat_ms < 400
        # a camera that stops delivering
        state["hand_at"] = None
        lw.arm(P_FROM, P_TO, caps_along(P_FROM, P_TO), World())
        lw.start()
        time.sleep(0.3)
        state["stall_B"] = True
        t0 = time.monotonic()
        while lw.tripped() is None and time.monotonic() - t0 < 2.0:
            time.sleep(0.005)
        ev = lw.tripped()
        lw.stop()
        print(f"camera B stalls -> {ev.kind if ev else None} after {(time.monotonic() - t0) * 1000:.0f} ms")
        assert ev is not None and ev.kind == "stale_frames" and ev.cam == "B"
    finally:
        cams.close()


def test_no_fresh_frame_at_arm_fails_closed():
    class Half(FakeCams):
        def fresh_frames(self, after=None, timeout=1.5):
            return {"A": jpeg(REAL["A"])}, {"A": {"fresh": True, "after_s": 0.0}, "B": {"fresh": False}}

    lw = LiveWatch(Half({}), models_fn, S2R)
    lw.arm(P_FROM, P_TO, caps_along(P_FROM, P_TO), World())
    ev = lw.tripped()
    assert ev is not None and ev.kind == "camera_lost" and ev.cam == "B"


def test_never_uses_frames_older_than_arm():
    """A reader holding a frame grabbed BEFORE arm() (the Windows queue problem) must not be used as fresh."""
    class OldReader(FakeReader):
        pass

    def gen(role, k):
        return jpeg(REAL[role])

    cams = FakeFreshCams(gen, fps=30.0)
    try:
        time.sleep(0.2)
        for rd in cams.readers.values():
            rd._stop = True                                   # frames stop: the newest one predates arm()
        time.sleep(0.1)
        lw = LiveWatch(cams, models_fn, S2R, {"fresh_timeout_s": 0.2})
        lw.arm(P_FROM, P_TO, caps_along(P_FROM, P_TO), World())
        ev = lw.tripped()
        assert ev is not None and ev.kind == "camera_lost"
        assert not lw.poles
    finally:
        cams.close()


def test_never_commands_anything():
    """No call that moves the arm or writes a register, and no import of the robot link, in wrist.py / monitor.py."""
    import ast
    bad_calls = {"move", "halt", "write_reg", "set_reg", "write_register", "set_register", "send", "run"}
    for name in ("monitor.py", "wrist.py"):
        tree = ast.parse(open(os.path.join(ROOT, "collide", name)).read())
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                assert node.func.attr not in bad_calls, (name, node.func.attr, node.lineno)
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                mods = [a.name for a in node.names] + ([node.module] if getattr(node, "module", None) else [])
                for m in mods:
                    assert not any(w in (m or "") for w in ("realarm", "robotlink", "touch", "lab.robots")), (name, m)


def test_wrist_during_descend():
    """A straight descend: LiveWatch compares wrist frames ~0.15 s apart with WristGuard.looming; a frozen wrist
    camera is reported.  Wrist frames come from tests_collide/test_wrist.py's synthetic descend pairs."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import test_wrist as TW
    from collide.wrist import WristGuard
    g = WristGuard(wrist_auto=TW.WA)
    p_hi, p_lo = [CUP[0], CUP[1], 160.0, 0.0], [CUP[0], CUP[1], 80.0, 0.0]
    out = {}
    for name in ("plain", "close box"):
        extra = None
        if name == "close box":
            def extra(f0, f1):
                for f, k in ((f0, 0.0), (f1, 0.16)):
                    n = int(260 * (1 + k))
                    b = np.zeros((n, n, 3), np.uint8)
                    b[:] = (60, 90, 160)
                    cv2.putText(b, "TOOLBOX", (10, n // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (20, 20, 20), 4)
                    cv2.rectangle(b, (8, 8), (n - 8, n - 8), (30, 30, 30), 6)
                    c = TW.U_REF + [0.0, -60.0] + np.array([450.0, 250.0]) * (1 + k)
                    f[int(c[1] - n / 2):int(c[1] - n / 2) + n, int(c[0] - n / 2):int(c[0] - n / 2) + n] = b
        f0, f1 = TW._descend_pair(g, seed=1, extra=extra)
        frames = {"A": jpeg(REAL["A"]), "B": jpeg(REAL["B"]), "wrist": f0}
        lw = LiveWatch(FakeCams(frames), models_fn, S2R, {"wrist_guard": g})
        lw.arm(p_hi, p_lo, caps_along(p_hi, p_lo), World())
        assert lw.descend
        t = lw.t_arm + 0.2
        lw.process("wrist", f1, t)
        out[name] = [e.kind for e in lw.all_events()]
    print(f"\nLiveWatch wrist during a descend: plain -> {out['plain']}, close box -> {out['close box']}")
    assert "looming" not in out["plain"] and "looming" in out["close box"]
    lw = LiveWatch(FakeCams({"A": jpeg(REAL["A"]), "wrist": f0}), models_fn, S2R)
    lw.arm(P_FROM, P_TO, caps_along(P_FROM, P_TO), World())
    for k in range(5):
        lw.process("wrist", f0, lw.t_arm + 0.05 + k / 30)
    assert any(e.kind == "stale_frames" and e.cam == "wrist" for e in lw.all_events())
