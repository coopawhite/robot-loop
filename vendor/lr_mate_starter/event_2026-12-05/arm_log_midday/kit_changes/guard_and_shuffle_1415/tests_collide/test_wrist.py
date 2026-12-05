"""Tests for collide/wrist.py (WristGuard) on synthetic wrist views built from the REAL pictures:

  * the sheet: pole camera A's real picture of the empty sheet (runs/realcam/index_1.jpg) warped to a top-down
    view at the wrist camera's taught scale (realcam/wrist_auto.json), centred where the wrist sees "under the cup";
  * the cup: the real cup pixels from the real wrist frame runs/realcam/index_0.jpg (turned 180 as cams.json says);
  * the target: a 2x4 brick (128 x 64 mm top, studs, one side showing) in real khaki / yellow colours, or the REAL
    green / orange 60 mm cube tops cut from runs/realcam/find_20261205_105346/A_raw.jpg;
  * a hand: a skin-coloured palm + fingers patch.

Run:  python -m pytest tests_collide/test_wrist.py -q -s       (-s prints the false-alarm / miss table)
"""
from __future__ import annotations

import json
import math
import os
import sys

import cv2
import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from collide.wrist import WristGuard  # noqa: E402

RUNS = os.path.join(ROOT, "runs", "realcam")
WA = json.load(open(os.path.join(ROOT, "realcam", "wrist_auto.json")))
U_REF = np.array(WA["fits"]["95"]["u_ref"], float)
KHAKI_BGR = (40, 72, 84)          # sampled from the tall khaki brick in A_raw (H 17, S 90, V ~ 57 under the arm)
KHAKI_LIT_BGR = (70, 120, 140)    # the same brick lit from above (as the wrist sees a top face)
YELLOW_BGR = (40, 200, 235)


# ------------------------------------------------------------------ synthetic wrist views
_cache = {}


def _sheet_model():
    if "A" not in _cache:
        from realcam.cameras import cam_models
        img = cv2.imread(os.path.join(RUNS, "index_1.jpg"))
        m = cam_models({"A": img})["A"]
        _cache["A"] = (img, m)
    return _cache["A"]


def _cup_patch():
    if "cup" not in _cache:
        w = cv2.rotate(cv2.imread(os.path.join(RUNS, "index_0.jpg")), cv2.ROTATE_180)
        _cache["cup"] = w
    return _cache["cup"]


def _cube_top(colour):
    """Real cube top face pixels (square crop) from A_raw."""
    key = "cube_" + colour
    if key not in _cache:
        A = cv2.imread(os.path.join(RUNS, "find_20261205_105346", "A_raw.jpg"))
        box = {"green": (1215, 560, 1275, 620), "orange": (975, 640, 1045, 700)}[colour]
        x0, y0, x1, y1 = box
        _cache[key] = A[y0:y1, x0:x1].copy()
    return _cache[key]


def wrist_view(guard: WristGuard, sheet_xy=(210.0, 150.0), yaw_deg=20.0, hover_h=35.0, top_h=38.4,
               bright=1.0, seed=0, cup=True):
    """A 1920 x 1080 wrist view at hover: real sheet (warped from pole camera A) at the right depth + the real cup."""
    img, m = _sheet_model()
    f = guard.c["f_px"]
    d_sheet = guard.cam_above + hover_h + top_h
    s = f / d_sheet
    th = math.radians(yaw_deg)
    Rc = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    # canvas q -> sheet p:  p = p0 + Rc^T (q - u) / s
    Ri = Rc.T / s
    H_c2s = np.eye(3)
    H_c2s[:2, :2] = Ri
    H_c2s[:2, 2] = np.asarray(sheet_xy, float) - Ri @ U_REF
    R, t, K = np.asarray(m["R"]), np.asarray(m["t"]).reshape(3), np.asarray(m["K"])
    H_s2a = K @ np.c_[R[:, 0], R[:, 1], t]
    M = H_s2a @ H_c2s
    out = cv2.warpPerspective(img, M, (1920, 1080), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_REFLECT)
    rng = np.random.default_rng(seed)
    out = np.clip(out.astype(np.float32) * bright + rng.normal(0, 2.0, out.shape), 0, 255).astype(np.uint8)
    if cup:
        paste_cup(guard, out)
    return out


def paste_cup(guard, img):
    w = _cup_patch()
    x0, y0, x1, y1 = guard.c["cup_box_frac"]
    H, W = img.shape[:2]
    ys, xs = slice(int(y0 * H), int(y1 * H)), slice(int(x0 * W), int(x1 * W))
    img[ys, xs] = w[ys, xs]


def draw_brick(img, centre, s_top, yaw_deg=0.0, colour=KHAKI_LIT_BGR, l=128.0, w=64.0, side_h=38.4, seed=1):
    """A 2x4 brick seen from above: top face, 8 studs, one side face showing (oblique view), a little texture."""
    rng = np.random.default_rng(seed)
    cx, cy = centre
    a = math.radians(yaw_deg)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    hl, hw = l / 2 * s_top, w / 2 * s_top
    top = (np.array([[-hl, -hw], [hl, -hw], [hl, hw], [-hl, hw]]) @ R.T + [cx, cy])
    side = top + [0, side_h * s_top * 0.35]                       # the side facing the camera, a bit below
    poly = cv2.convexHull(np.vstack([top, side]).astype(np.float32)).astype(np.int32)
    dark = tuple(int(v * 0.62) for v in colour)
    cv2.fillConvexPoly(img, poly, dark, cv2.LINE_AA)
    cv2.fillConvexPoly(img, top.astype(np.int32), colour, cv2.LINE_AA)
    for i in range(4):
        for j in range(2):
            p = (np.array([(-1.5 + i) * 32.0, (-0.5 + j) * 32.0]) * s_top) @ R.T + [cx, cy]
            r = int(12 * s_top)
            cv2.circle(img, tuple(int(v) for v in p), r, tuple(int(v * 0.8) for v in colour), -1, cv2.LINE_AA)
            cv2.circle(img, tuple(int(v) for v in p - [0, 2]), r - 2, tuple(min(255, int(v * 1.08)) for v in colour),
                       -1, cv2.LINE_AA)
    x0, y0 = poly.min(0)[0] if poly.ndim == 3 else poly.min(0)
    msk = np.zeros(img.shape[:2], np.uint8)
    cv2.fillConvexPoly(msk, poly, 1)
    noise = rng.normal(0, 3.0, img.shape)
    img[:] = np.where(msk[..., None] > 0, np.clip(img + noise, 0, 255), img).astype(np.uint8)
    return img


def paste_cube(img, centre, s_top, colour="green", size=60.0):
    p = _cube_top(colour)
    n = int(size * s_top)
    p = cv2.resize(p, (n, n), interpolation=cv2.INTER_LINEAR)
    x0, y0 = int(centre[0] - n / 2), int(centre[1] - n / 2)
    side = (p.astype(np.float32) * 0.6).astype(np.uint8)
    sh = int(n * 0.25)
    img[y0 + sh:y0 + sh + n, x0:x0 + n] = side[:img.shape[0] - y0 - sh, :]
    img[y0:y0 + n, x0:x0 + n] = p
    return img


def draw_hand(img, centre, scale_px_mm, angle_deg=30.0, seed=3):
    """A palm (90 x 100 mm) + 4 fingers (18 x 75 mm), skin colour with texture."""
    rng = np.random.default_rng(seed)
    msk = np.zeros(img.shape[:2], np.uint8)
    cx, cy = centre
    a = math.radians(angle_deg)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    cv2.ellipse(msk, (int(cx), int(cy)), (int(45 * scale_px_mm), int(50 * scale_px_mm)), angle_deg, 0, 360, 1, -1)
    for k in range(4):
        base = np.array([(-27 + 18 * k), -45.0])
        tip = base + [0, -75.0]
        p0 = (base * scale_px_mm) @ R.T + [cx, cy]
        p1 = (tip * scale_px_mm) @ R.T + [cx, cy]
        cv2.line(msk, tuple(int(v) for v in p0), tuple(int(v) for v in p1), 1, int(16 * scale_px_mm))
    skin = np.zeros_like(img, dtype=np.float32)
    skin[:] = (115, 145, 195)
    shade = cv2.GaussianBlur(rng.normal(0, 18, img.shape[:2]).astype(np.float32), (0, 0), 6)
    skin += shade[..., None]
    img[:] = np.where(msk[..., None] > 0, np.clip(skin, 0, 255), img).astype(np.uint8)
    return img


@pytest.fixture(scope="module")
def guard():
    return WristGuard(wrist_auto=WA)


def s_top(guard, hover_h):
    return guard.c["f_px"] / (guard.cam_above + hover_h)


# ------------------------------------------------------------------ basic geometry
def test_scale_from_wrist_auto(guard):
    J = np.asarray(WA["fits"]["95"]["J"])
    s_fit = math.sqrt(abs(np.linalg.det(J)))                     # px/mm at the cube top, 35 mm under the cup tip
    assert abs(guard.scale(35.0) - s_fit) < 0.05 * s_fit
    assert 150 < guard.cam_above < 350


def test_real_wrist_frame_is_not_bare(guard):
    """index_0.jpg (turned 180, as the kit reads it) has a compressor and the wall where 'under the cup' would be."""
    w = cv2.rotate(cv2.imread(os.path.join(RUNS, "index_0.jpg")), cv2.ROTATE_180)
    r = guard.check_below(w, {"what": "bare_sheet", "hover_h": 35.0})
    print("\nreal index_0 as bare_sheet:", r["ok"], r["reason"])
    assert not r["ok"]


# ------------------------------------------------------------------ check_below: counts over many cases
def _cases(guard):
    """(name, frame, expect, should_be_ok) over random sheet positions, yaws and brightness."""
    rng = np.random.default_rng(7)
    out = []
    for k in range(10):
        hov = float(rng.choice([30.0, 35.0, 45.0]))
        xy = (float(rng.uniform(110, 310)), float(rng.uniform(90, 210)))
        yaw = float(rng.uniform(-40, 40))
        br = float(rng.choice([0.9, 1.0, 1.1]))
        st = s_top(guard, hov)
        u = U_REF + rng.normal(0, 8, 2)                            # where the brick is: within a few mm
        by = float(rng.uniform(-30, 30))
        # good picks / places
        f = wrist_view(guard, xy, yaw, hov, 38.4, br, seed=k)
        draw_brick(f, u, st, by, KHAKI_LIT_BGR, side_h=76.8, seed=k)
        out.append(("khaki brick", f, {"what": "brick", "colour": "khaki", "hover_h": hov}, True))
        f = wrist_view(guard, xy, yaw, hov, 38.4, br, seed=k + 100)
        draw_brick(f, u, st, by, YELLOW_BGR, seed=k)
        out.append(("yellow brick", f, {"what": "brick", "colour": "yellow", "hover_h": hov}, True))
        f = wrist_view(guard, xy, yaw, hov, 60.0, br, seed=k + 200)
        paste_cube(f, u, st, "green")
        out.append(("green cube", f, {"what": "cube", "colour": "green", "hover_h": hov}, True))
        f = wrist_view(guard, xy, yaw, hov, 230.4, br, seed=k + 300)
        draw_brick(f, u, st, by, YELLOW_BGR, seed=k)
        out.append(("tower top (yellow)", f, {"what": "tower_top", "colour": "yellow", "hover_h": hov}, True))
        f = wrist_view(guard, xy, yaw, hov, 0.0, br, seed=k + 400)
        out.append(("bare sheet", f, {"what": "bare_sheet", "hover_h": hov}, True))
        # wrong things
        f = wrist_view(guard, xy, yaw, hov, 38.4, br, seed=k + 500)
        out.append(("brick missing", f, {"what": "brick", "colour": "yellow", "hover_h": hov}, False))
        f = wrist_view(guard, xy, yaw, hov, 38.4, br, seed=k + 600)
        draw_brick(f, U_REF + [rng.choice([-1, 1]) * 60 * st, rng.choice([-1, 1]) * 25 * st], st, by, YELLOW_BGR)
        out.append(("brick 60 mm off", f, {"what": "brick", "colour": "yellow", "hover_h": hov}, False))
        f = wrist_view(guard, xy, yaw, hov, 60.0, br, seed=k + 700)
        paste_cube(f, u, st, "green")
        out.append(("green cube, yellow expected", f, {"what": "brick", "colour": "yellow", "hover_h": hov}, False))
        f = wrist_view(guard, xy, yaw, hov, 0.0, br, seed=k + 800)
        draw_brick(f, U_REF + [float(rng.uniform(-40, 40)) * st, 0], st, by, KHAKI_LIT_BGR)
        out.append(("brick on the place spot", f, {"what": "bare_sheet", "hover_h": hov}, False))
        f = wrist_view(guard, xy, yaw, hov, 0.0, br, seed=k + 900)
        draw_hand(f, U_REF + rng.normal(0, 30, 2), st * 0.9, float(rng.uniform(0, 180)), seed=k)
        out.append(("hand on the place spot", f, {"what": "bare_sheet", "hover_h": hov}, False))
        f = wrist_view(guard, xy, yaw, hov, 38.4, br, seed=k + 1000)
        draw_brick(f, u, st, by, YELLOW_BGR, seed=k)
        draw_brick(f, u + [0, 70 * st], st, by + 5, KHAKI_LIT_BGR, seed=k + 1)
        out.append(("two bricks side by side", f, {"what": "brick", "colour": "yellow", "hover_h": hov}, False))
    return out


def test_check_below_counts(guard):
    table = {}
    times = []
    fails = []
    for name, f, exp, good in _cases(guard):
        r = guard.check_below(f, exp)
        times.append(guard.last_ms)
        t = table.setdefault(name, [0, 0, good])
        t[1] += 1
        wrong = (r["ok"] != good)
        if wrong:
            t[0] += 1
            fails.append((name, r["reason"]))
    print("\ncheck_below on synthetic wrist views (real sheet + real cup):")
    for name, (bad, n, good) in table.items():
        print(f"  {name:32s} {'false alarms' if good else 'misses':12s} {bad}/{n}")
    for nm, why in fails[:12]:
        print("   wrong:", nm, "->", why)
    print(f"  check_below time: median {np.median(times):.1f} ms, max {np.max(times):.1f} ms (1920x1080 in, 480 wide)")
    fa = sum(v[0] for v in table.values() if v[2])
    miss = sum(v[0] for v in table.values() if not v[2])
    n_good = sum(v[1] for v in table.values() if v[2])
    n_bad = sum(v[1] for v in table.values() if not v[2])
    assert fa <= 0.05 * n_good, f"false alarms {fa}/{n_good}"
    assert miss <= 0.05 * n_bad, f"misses {miss}/{n_bad}"


def test_white_brick_is_unsure(guard):
    f = wrist_view(guard, hover_h=35.0)
    r = guard.check_below(f, {"what": "brick", "colour": "white", "hover_h": 35.0})
    assert r["ok"] and r["unsure"]


def test_covered_and_none(guard):
    assert not guard.check_below(None, {"what": "brick"})["ok"]
    dark = np.full((1080, 1920, 3), 8, np.uint8)
    r = guard.check_below(dark, {"what": "bare_sheet"})
    assert not r["ok"] and "covered" in r["reason"]


def test_pick_while_holding_refused(guard):
    f = wrist_view(guard)
    assert not guard.check_below(f, {"what": "brick", "held": True})["ok"]


# ------------------------------------------------------------------ holding a brick
def _held_view(guard, seed, place_clear=True, hover_h=80.0, colour=YELLOW_BGR):
    """Holding a yellow brick: it hangs right under the cup, close to the camera (big), hiding the target."""
    rng = np.random.default_rng(seed)
    xy = (float(rng.uniform(110, 310)), float(rng.uniform(90, 210)))
    f = wrist_view(guard, xy, float(rng.uniform(-40, 40)), hover_h, 0.0, seed=seed)
    st = s_top(guard, hover_h)
    if not place_clear:
        draw_brick(f, U_REF + [float(rng.choice([-1, 1])) * 115 * st, float(rng.uniform(-20, 20)) * st], st,
                   float(rng.uniform(-20, 20)), KHAKI_LIT_BGR, seed=seed)
    # the held brick: its top face is at the cup tip (s at 0 mm below the tip), centred under the cup's lower edge
    s_held = guard.c["f_px"] / (guard.cam_above + 20.0)
    x0, y0, x1, y1 = guard.c["cup_box_frac"]
    c = ((x0 + x1) / 2 * 1920, y1 * 1080 + 32 * s_held)
    draw_brick(f, c, s_held, 0.0, colour, side_h=38.4, seed=seed)
    paste_cup(guard, f)
    return f


def test_holding_place_on_sheet(guard):
    g = WristGuard(wrist_auto=WA)
    exp = {"what": "bare_sheet", "hover_h": 80.0, "held": True, "held_colour": "yellow", "footprint_mm": [128, 64]}
    fa = sum(not g.check_below(_held_view(g, s, True), exp)["ok"] for s in range(6))
    miss = sum(g.check_below(_held_view(g, s + 50, False), exp)["ok"] for s in range(6))
    # learn the held brick's pixels from good holding views, then check again
    for s in range(6):
        g.learn(_held_view(g, s + 100, True), exp)
    learnt = g.self_learnt.get(("yellow", (128, 64))) is not None
    fa2 = sum(not g.check_below(_held_view(g, s + 200, True), exp)["ok"] for s in range(6))
    miss2 = sum(g.check_below(_held_view(g, s + 250, False), exp)["ok"] for s in range(6))
    r = g.check_below(_held_view(g, 300, True), exp)
    print(f"\nholding, place on bare sheet: before learning false alarms {fa}/6, misses {miss}/6; "
          f"after learning (held mask learnt: {learnt}) false alarms {fa2}/6, misses {miss2}/6; "
          f"visible {r.get('visible_frac')}, held mask from: {r.get('held_mask')}")
    assert fa + fa2 <= 1 and miss + miss2 <= 1


def test_holding_place_on_tower_is_unsure(guard):
    f = _held_view(guard, 5, True)
    r = guard.check_below(f, {"what": "tower_top", "hover_h": 80.0, "held": True, "held_colour": "yellow"})
    assert r["ok"] and r["unsure"]


# ------------------------------------------------------------------ learning the expected pixel
def test_learn_moves_expected_pixel():
    g = WristGuard(wrist_auto=WA)
    exp = {"what": "brick", "colour": "yellow", "hover_h": 35.0}
    st = s_top(g, 35.0)
    shift = np.array([22.0, -10.0]) * st                           # the real target sits ~24 mm off u_ref
    for k in range(3):
        f = wrist_view(g, hover_h=35.0, seed=k)
        draw_brick(f, U_REF + shift, st, 5.0, YELLOW_BGR, seed=k)
        g.learn(f, exp)
    u, _, _, src = g.expected_px(35.0, 1920, 1080, exp)
    assert src.startswith("learnt")
    assert np.linalg.norm(u - (U_REF + shift)) < 0.35 * np.linalg.norm(shift) + 15


# ------------------------------------------------------------------ looming
def _zoom(img, foe, k):
    M = np.float32([[1 + k, 0, -k * foe[0]], [0, 1 + k, -k * foe[1]]])
    return cv2.warpAffine(img, M, (img.shape[1], img.shape[0]), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)


def _descend_pair(guard, k_bg=0.03, k_t=0.05, seed=0, extra=None, bright=1.0):
    """Two wrist frames 0.15 s apart in a descend: the sheet zooms by k_bg, the brick (closer) by k_t, about the
    focus of expansion; the cup stays put.  extra(frame0, frame1) adds an intruder."""
    st = s_top(guard, 80.0)
    base = wrist_view(guard, hover_h=80.0, top_h=38.4, seed=seed, cup=False)
    layer = base.copy()
    draw_brick(layer, U_REF, st, 10.0, KHAKI_LIT_BGR, seed=seed)
    msk = (np.abs(layer.astype(int) - base.astype(int)).sum(2) > 0).astype(np.uint8)
    foe = U_REF + [0.0, -60.0]
    f0 = layer.copy()
    b1 = _zoom(base, foe, k_bg)
    l1 = _zoom(layer, foe, k_t)
    m1 = _zoom(msk, foe, k_t) > 0
    f1 = np.where(m1[..., None], l1, b1)
    f1 = np.clip(f1.astype(np.float32) * bright + np.random.default_rng(seed).normal(0, 2, f1.shape), 0, 255).astype(np.uint8)
    if extra is not None:
        extra(f0, f1)
    paste_cup(guard, f0)
    paste_cup(guard, f1)
    return f0, f1


def test_looming_counts(guard):
    times = []
    res = {"plain descend": [0, 0], "descend + 10 % brighter": [0, 0], "close box": [0, 0], "hand sweeping": [0, 0]}

    def close_box(seed):
        def ex(f0, f1):
            rng = np.random.default_rng(seed)
            c = U_REF + [float(rng.choice([-1, 1])) * rng.uniform(380, 520), float(rng.uniform(120, 320))]
            box = np.zeros((260, 260, 3), np.uint8)
            box[:] = (60, 90, 160)
            cv2.putText(box, "TOOLBOX", (10, 140), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (20, 20, 20), 4)
            cv2.rectangle(box, (8, 8), (250, 250), (30, 30, 30), 6)
            for f, k in ((f0, 0.0), (f1, 0.16)):                   # about 3x the brick's expansion: much closer
                n = int(260 * (1 + k))
                b = cv2.resize(box, (n, n))
                cc = U_REF + [0.0, -60.0] + (c - U_REF - [0.0, -60.0]) * (1 + k)
                x0, y0 = int(cc[0] - n / 2), int(cc[1] - n / 2)
                x0, y0 = max(0, min(1920 - n, x0)), max(0, min(1080 - n, y0))
                f[y0:y0 + n, x0:x0 + n] = b
        return ex

    def hand(seed):
        def ex(f0, f1):
            rng = np.random.default_rng(seed)
            c = U_REF + [float(rng.uniform(-500, 500)), float(rng.uniform(150, 350))]
            v = np.array([float(rng.choice([-1, 1])) * 140.0, 30.0])
            draw_hand(f0, c, 2.2, 40.0, seed)
            draw_hand(f1, c + v, 2.2, 40.0, seed)
        return ex

    for s in range(6):
        for name, kw in (("plain descend", {}), ("descend + 10 % brighter", {"bright": 1.1}),
                         ("close box", {"extra": close_box(s)}), ("hand sweeping", {"extra": hand(s)})):
            f0, f1 = _descend_pair(guard, seed=s, **kw)
            r = guard.looming(f0, f1)
            times.append(guard.last_loom_ms)
            res[name][1] += 1
            should_trip = name in ("close box", "hand sweeping")
            if (not r["ok"]) != should_trip:
                res[name][0] += 1
                print("   looming wrong:", name, s, r.get("reason"), r.get("worst_ratio"), r.get("flagged_frac"))
    print("\nlooming on synthetic descend pairs (0.15 s apart, real sheet):")
    for name, (bad, n) in res.items():
        print(f"  {name:26s} {'misses' if name in ('close box', 'hand sweeping') else 'false alarms':12s} {bad}/{n}")
    print(f"  looming time: median {np.median(times):.1f} ms, max {np.max(times):.1f} ms (240 wide)")
    assert res["plain descend"][0] + res["descend + 10 % brighter"][0] <= 1
    assert res["close box"][0] + res["hand sweeping"][0] <= 2


def test_looming_dark_all_at_once(guard):
    f0 = wrist_view(guard)
    f1 = np.full_like(f0, 10)
    assert not guard.looming(f0, f1)["ok"]
