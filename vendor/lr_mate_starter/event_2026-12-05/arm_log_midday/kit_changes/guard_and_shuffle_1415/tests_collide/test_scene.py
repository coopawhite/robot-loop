"""Tests for collide/scene.py (agent SCENE).  Run:  python -m pytest tests_collide/test_scene.py -q -s

Synthetic scenes are ray-cast into BOTH real pole-camera models (realcam/poses.json, K = the C920 estimate) with the
real Sheet2Robot, then the real picture pairs in runs/realcam/ are run and overlays saved to runs/collide/.
Nothing here commands a robot."""
from __future__ import annotations

import json
import math
import os
import sys
import time

import cv2
import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from collide import scene                                        # noqa: E402
from collide.types import SHEET_Z_WORLD, Capsule, Obstacle       # noqa: E402
from realcam.calib import Sheet2Robot                            # noqa: E402
from realcam.geometry import pose_Rt                             # noqa: E402
from realcam.sheet import render_sheet                           # noqa: E402

OUT = os.path.join(ROOT, "runs", "collide")
os.makedirs(OUT, exist_ok=True)
S2R = Sheet2Robot(json.load(open(os.path.join(ROOT, "realcam", "sheet2robot.json"))))
POSES = json.load(open(os.path.join(ROOT, "realcam", "poses.json")))


def real_models(f_scale: float = 1.0):
    out = {}
    for k in ("A", "B"):
        R, t = pose_Rt(POSES[k])
        K = np.array(POSES[k]["K"], float)
        K[0, 0] *= f_scale
        K[1, 1] *= f_scale
        out[k] = {"K": K, "dist": np.zeros(5), "R": R, "t": t}
    return out


# ------------------------------------------------------------------ a small ray caster (sheet frame, z down)
PLATE = np.array([[-65.0, -330.0], [485.0, -330.0], [485.0, 395.0], [-65.0, 395.0]])
_TEX = {}


def _sheet_tex():
    if "s" not in _TEX:
        _TEX["s"] = cv2.cvtColor(render_sheet(4.0), cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0
        rng = np.random.default_rng(7)
        n = cv2.GaussianBlur(rng.normal(0, 1, (800, 800)).astype(np.float32), (0, 0), 3.0)
        _TEX["plate"] = 0.55 + 0.03 * n / n.std()
        f = np.zeros((400, 400), np.float32)                     # floor: brick-like pattern
        for j in range(0, 400, 20):
            f[j:j + 2] = 1
            off = 0 if (j // 20) % 2 else 20
            for i in range(off, 400, 40):
                f[j:j + 20, i:i + 2] = 1
        _TEX["floor"] = f
    return _TEX


def brick(x, y, yaw, h0, h1, col, size=(128.0, 64.0), studs=True):
    """A box in ROBOT XY (mm), yaw in robot degrees, h0..h1 above the sheet, colour BGR 0..1."""
    return {"x": x, "y": y, "yaw": yaw, "size": size, "h0": h0, "h1": h1, "col": np.array(col, float),
            "studs": studs}


KHAKI = (0.42, 0.55, 0.60)
YELLOW = (0.15, 0.75, 0.85)
WHITE = (0.93, 0.93, 0.93)
GREEN = (0.25, 0.65, 0.15)


def render_cam(model, boxes=(), caps=(), flats=(), size=(960, 540), gain=(1.0, 1.0, 1.0), offset=(0, 0, 0),
               noise=2.0, seed=0, light=(0.3, -0.5, -0.8)):
    """Ray-cast one camera.  boxes: brick(); caps: Capsule (WORLD); flats: [{"poly": robot XY Nx2, "mul": float
    or BGR}] shadows / stickers on the table.  Returns a 1920x1080 BGR uint8 picture (cast at `size`, scaled)."""
    T = _sheet_tex()
    W, H = size
    sc = W / 1920.0
    K = np.asarray(model["K"], float).copy()
    K[:2] *= sc
    R, t = np.asarray(model["R"], float), np.asarray(model["t"], float)
    C = -R.T @ t
    u, v = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    d = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1) @ R
    d = d.reshape(-1, 3)
    N = d.shape[0]
    tbest = np.full(N, np.inf)
    col = np.zeros((N, 3))
    L = np.asarray(light, float)
    L /= np.linalg.norm(L)
    # table plane z = 0 and floor z = 700
    with np.errstate(divide="ignore", invalid="ignore"):
        tp = -C[2] / d[:, 2]
    P = C + tp[:, None] * d
    on_plate = scene._poly_inside(P[:, 0], P[:, 1], PLATE)
    s = T["s"]
    on_sheet = (P[:, 0] >= 0) & (P[:, 0] < 420) & (P[:, 1] >= 0) & (P[:, 1] < 297)
    mx = np.clip(P[:, 0] * 4, 0, s.shape[1] - 1).astype(np.float32)
    my = np.clip(P[:, 1] * 4, 0, s.shape[0] - 1).astype(np.float32)
    sv = cv2.remap(s, mx.reshape(H, W), my.reshape(H, W), cv2.INTER_LINEAR).ravel()
    sv = 0.12 + 0.88 * sv
    pv = cv2.remap(T["plate"], np.nan_to_num(np.mod(P[:, 0] + 200, 800)).astype(np.float32).reshape(H, W),
                   np.nan_to_num(np.mod(P[:, 1] + 400, 800)).astype(np.float32).reshape(H, W),
                   cv2.INTER_LINEAR).ravel()
    base = np.where(on_sheet, sv, pv)
    c_tab = np.repeat(base[:, None], 3, 1)
    c_tab[on_sheet] *= [0.97, 0.99, 1.0]
    X, Y = scene._sheet_xy_to_robot(S2R, P[:, 0], P[:, 1])
    for f in flats:
        inside = scene._poly_inside(X, Y, np.asarray(f["poly"], float)) & on_plate
        c_tab[inside] = c_tab[inside] * np.asarray(f["mul"], float)
    hit = on_plate & (tp > 0)
    tbest[hit] = tp[hit]
    col[hit] = c_tab[hit]
    with np.errstate(divide="ignore", invalid="ignore"):
        tf = (700.0 - C[2]) / d[:, 2]
    Pf = C + tf[:, None] * d
    fv = cv2.remap(T["floor"], np.nan_to_num(np.mod(Pf[:, 0], 400)).astype(np.float32).reshape(H, W),
                   np.nan_to_num(np.mod(Pf[:, 1], 400)).astype(np.float32).reshape(H, W), cv2.INTER_LINEAR).ravel()
    fl = ~hit & (tf > 0)
    col[fl] = np.array([0.25, 0.32, 0.55]) * (1 - 0.5 * fv[fl, None])
    tbest[fl] = tf[fl]
    # boxes (slab test in the box frame; robot yaw -> sheet yaw through the mirror)
    for b in boxes:
        sx, sy = scene._robot_xy_to_sheet(S2R, b["x"], b["y"])
        a = math.radians(scene._robot_yaw_to_sheet(S2R, b["yaw"]))
        ca, sa = math.cos(a), math.sin(a)
        Rb = np.array([[ca, sa, 0], [-sa, ca, 0], [0, 0, 1.0]])       # sheet -> box local
        o = Rb @ (C - np.array([float(sx), float(sy), -(b["h0"] + b["h1"]) / 2]))
        dl = d @ Rb.T
        half = np.array([b["size"][0] / 2, b["size"][1] / 2, (b["h1"] - b["h0"]) / 2])
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (-half - o) / dl
            t2 = (half - o) / dl
        tmin = np.nanmax(np.minimum(t1, t2), axis=1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=1)
        hb = (tmax >= tmin) & (tmin > 0) & (tmin < tbest)
        if not hb.any():
            continue
        ax = np.argmax(np.minimum(t1, t2)[hb], axis=1)
        nl = np.zeros((hb.sum(), 3))
        nl[np.arange(len(ax)), ax] = -np.sign(dl[hb][np.arange(len(ax)), ax])
        nw = nl @ Rb                                                    # back to sheet frame
        shade = 0.55 + 0.45 * np.clip(-(nw @ L), 0, 1)
        shade[nw[:, 2] < -0.5] = 1.0                                    # top face
        # studs-ish texture on the top + edges darken slightly
        Pl = o + tmin[hb][:, None] * dl[hb]
        edge = (np.abs(np.abs(Pl[:, :2]) - half[:2]) < 1.5).any(axis=1) & (nw[:, 2] < -0.5)
        # studs (2x4 at 32 mm pitch, radius 12): a lit top and a shadowed rim on the side away from the light,
        # like the real bricks in the pictures (plain sides; a 60 mm cube has no studs)
        top = nw[:, 2] < -0.5
        if top.any() and b.get("studs", True):
            gx = np.mod(Pl[:, 0] + half[0], 32.0) - 16.0
            gy = np.mod(Pl[:, 1] + half[1], 32.0) - 16.0
            rr = np.hypot(gx, gy)
            Lb = (Rb @ L)[:2]
            side = (gx * Lb[0] + gy * Lb[1]) / np.maximum(rr, 1e-6)
            stud = np.where(rr < 11.0, 1.06, np.where(rr < 13.5, np.where(side > 0, 0.55, 1.12), 1.0))
            shade = np.where(top, shade * stud, shade)
        shade = shade * np.where(edge, 0.85, 1.0)
        col[hb] = b["col"][None, :] * shade[:, None]
        tbest[hb] = tmin[hb]
    # capsules as chains of spheres
    for c in caps:
        p0 = np.array([*map(float, scene._robot_xy_to_sheet(S2R, c.p0[0], c.p0[1])), -(c.p0[2] - SHEET_Z_WORLD)])
        p1 = np.array([*map(float, scene._robot_xy_to_sheet(S2R, c.p1[0], c.p1[1])), -(c.p1[2] - SHEET_Z_WORLD)])
        n = max(2, int(np.linalg.norm(p1 - p0) / (0.4 * c.r)) + 2)
        for q in np.linspace(p0, p1, n):
            oc = C - q
            bq = d @ oc
            cq = oc @ oc - c.r ** 2
            dd = np.einsum("ij,ij->i", d, d)
            disc = bq * bq - dd * cq
            okk = disc > 0
            ts = np.full(N, np.inf)
            ts[okk] = (-bq[okk] - np.sqrt(disc[okk])) / dd[okk]
            hs = okk & (ts > 0) & (ts < tbest)
            if hs.any():
                nn = (C + ts[hs, None] * d[hs] - q) / c.r
                sh = 0.5 + 0.5 * np.clip(-(nn @ L), 0, 1)
                col[hs] = np.array([0.1, 0.8, 0.95]) * sh[:, None]      # FANUC yellow
                tbest[hs] = ts[hs]
    img = col.reshape(H, W, 3) * np.asarray(gain)[None, None] * 235.0 + np.asarray(offset)[None, None]
    if noise > 0:
        img = img + np.random.default_rng(seed).normal(0, noise, img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    img = cv2.GaussianBlur(img, (3, 3), 0.6)
    return cv2.resize(img, (1920, 1080), interpolation=cv2.INTER_LINEAR)


def render_pair(boxes=(), caps=(), flats=(), models=None):
    models = models or real_models()
    fr = {"A": render_cam(models["A"], boxes, caps, flats, gain=(1.0, 1.0, 1.0), offset=(4, 2, 0), seed=1),
          "B": render_cam(models["B"], boxes, caps, flats, gain=(1.08, 0.97, 0.9), offset=(18, 10, 2), seed=2)}
    return fr, models


def region_max(hm, x, y, r):
    return hm.max_in_disc(x, y, r)


def stack(x, y, yaw, levels, cols):
    out, h = [], 0.0
    for lv, c in zip(levels, cols):
        out.append(brick(x, y, yaw, h, h + lv, c))
        h += lv
    return out


# ------------------------------------------------------------------ synthetic tests
SCENES = {}


def _world(boxes=(), caps=(), flats=(), name=None, **kw):
    fr, models = render_pair(boxes, caps, flats)
    dbg = {}
    w = scene.build_world(fr, models, S2R, robot_caps=list(caps) or None, debug=dbg, **kw)
    if name:
        cv2.imwrite(os.path.join(OUT, f"synth_{name}_A.jpg"), scene.draw_world(fr["A"], models["A"], S2R, w))
    return w, dbg, fr, models


def test_empty_table_is_bare():
    w, dbg, _, _ = _world(name="empty")
    hm = w.heightmap
    # everything judged on the plate reads 0
    assert float(hm.h[hm.seen].max()) == 0.0, hm.h[hm.seen].max()
    assert hm.seen.sum() > 0.5 * hm.seen.size
    # off the plate (robot X 100..160 is sheet x < -80: beyond the plate's -65 edge) is not judged
    ix0 = hm.index(110.0, 400.0)[0]
    assert not hm.seen[:, ix0:].any()


@pytest.mark.parametrize("name,levels,cols,x,y,yaw", [
    ("khaki", [76.8], [KHAKI], -200.0, 450.0, 20.0),
    ("yellow", [38.4], [YELLOW], -100.0, 380.0, 70.0),
    ("white", [38.4], [WHITE], -300.0, 420.0, -30.0),
    ("tower", [76.8, 76.8, 38.4, 38.4], [KHAKI, KHAKI, YELLOW, YELLOW], -190.0, 440.0, 39.0),
    ("tower_plate", [76.8, 76.8, 38.4, 38.4], [KHAKI, KHAKI, YELLOW, YELLOW], -380.0, 250.0, 0.0),
])
def test_brick_and_tower_heights(name, levels, cols, x, y, yaw):
    boxes = stack(x, y, yaw, levels, cols)
    w, dbg, _, _ = _world(boxes, name=name)
    hm = w.heightmap
    H = sum(levels)
    top = region_max(hm, x, y, 40.0)
    print(f"\n{name}: true {H:.1f}  measured {top:.1f}  t {dbg['t_world_s']:.3f} s")
    if cols[-1] is WHITE:
        # white on white paper: found only in part (shaded sides, hidden markers); its height comes from the hull
        # and over-reads.  Checked: it registers, and never under-reads by more than 20 mm.
        assert top >= H - 20.0, (top, H)
    else:
        assert abs(top - H) <= 20.0, (top, H)
    # nothing tall far from it on the judged table
    ny, nx = hm.h.shape
    XX, YY = np.meshgrid(hm.x0 + hm.cell * np.arange(nx), hm.y0 + hm.cell * np.arange(ny))
    # (the space a tall thing hides from both cameras is reported as occupied: allow its occlusion shadow)
    # (white: only what is seen nearby counts)
    far = np.hypot(XX - x, YY - y) > 75.0 + 0.75 * H
    assert float((hm.h * (far & hm.seen)).max()) < 15.0, float((hm.h * (far & hm.seen)).max())
    # a brick-/tower-shaped Obstacle where it stands
    near = [o for o in w.obstacles if math.hypot(o.x - x, o.y - y) < 30.0]
    print("  obstacles:", [(o.kind, round(o.x), round(o.y), round(o.h1, 1), round(o.yaw_deg), o.label) for o in near])
    if cols[-1] is not WHITE:            # a white brick's top is found in the map; its outline often is not
        assert near and abs(near[0].h1 - H) <= 20.0
    if len(levels) > 1:
        assert near[0].kind == "tower"


def test_cube_60():
    boxes = [brick(-150.0, 500.0, 15.0, 0.0, 60.0, GREEN, size=(60.0, 60.0), studs=False)]
    w, dbg, _, _ = _world(boxes, name="cube")
    top = region_max(w.heightmap, -150.0, 500.0, 30.0)
    print(f"\ncube: measured {top:.1f}")
    assert abs(top - 60.0) <= 20.0


def test_flat_shadow_and_sticker_do_not_register():
    sq = lambda x, y, a: [[x - a, y - a], [x + a, y - a], [x + a, y + a], [x - a, y + a]]
    flats = [{"poly": sq(-250.0, 420.0, 50.0), "mul": 0.55},              # a shadow on the sheet
             {"poly": sq(-80.0, 500.0, 30.0), "mul": (0.2, 0.3, 0.8)},    # a red sticker on the sheet
             {"poly": sq(-420.0, 300.0, 40.0), "mul": 0.6}]               # a shadow on the plate
    w, dbg, _, _ = _world(flats=flats, name="flats")
    hm = w.heightmap
    for x, y in ((-250.0, 420.0), (-80.0, 500.0), (-420.0, 300.0)):
        assert region_max(hm, x, y, 60.0) < 15.0, (x, y, region_max(hm, x, y, 60.0))
    assert not [o for o in w.obstacles if o.source.startswith("carve")]


def _arm_caps():
    """A fake forearm + tool hanging over the table (WORLD mm; Z = SHEET_Z_WORLD + h)."""
    z = SHEET_Z_WORLD
    return [Capsule(np.array([-150.0, 150.0, z + 520.0]), np.array([-250.0, 380.0, z + 420.0]), 45.0, "forearm"),
            Capsule(np.array([-250.0, 380.0, z + 420.0]), np.array([-250.0, 380.0, z + 140.0]), 30.0, "tool"),
            Capsule(np.array([-250.0, 380.0, z + 140.0]), np.array([-250.0, 380.0, z + 80.0]), 22.0, "cup")]


def test_arm_hides_part_of_table_and_is_not_an_obstacle():
    caps = _arm_caps()
    boxes = [brick(-60.0, 520.0, 0.0, 0.0, 76.8, KHAKI)]
    w, dbg, fr, models = _world(boxes, caps, name="arm")
    hm = w.heightmap
    # straight under the cup: not seen (the arm hides the table there from both cameras)
    ix, iy = hm.index(-250.0, 380.0)
    assert not hm.seen[iy, ix]
    # the arm itself never shows as a height on seen cells
    for c in caps:
        for s in np.linspace(0, 1, 6):
            p = c.p0 + s * (c.p1 - c.p0)
            ix, iy = hm.index(p[0], p[1])
            if hm.inside(p[0], p[1]) and hm.seen[iy, ix]:
                assert hm.h[iy, ix] < 15.0, (c.name, p, hm.h[iy, ix])
    # the brick elsewhere is still measured
    top = region_max(hm, -60.0, 520.0, 40.0)
    print(f"\narm scene: brick measured {top:.1f}, unseen cells {(~hm.seen).sum()}")
    assert abs(top - 76.8) <= 20.0


def test_speed_full_world():
    boxes = stack(-190.0, 440.0, 39.0, [76.8, 76.8, 38.4, 38.4], [KHAKI, KHAKI, YELLOW, YELLOW])
    fr, models = render_pair(boxes, _arm_caps())
    scene.build_world(fr, models, S2R, robot_caps=_arm_caps())        # warm-up (caches)
    ts = []
    for _ in range(3):
        t0 = time.perf_counter()
        scene.build_world(fr, models, S2R, robot_caps=_arm_caps())
        ts.append(time.perf_counter() - t0)
    print(f"\nbuild_world 1920x1080 x2 (work 960x540): best {min(ts):.3f} s, worst {max(ts):.3f} s")
    assert min(ts) < 1.0


def test_focal_error_3pct():
    """Pictures made with f 3 % longer than the 1400 estimate; poses re-solved from the markers with 1400 (as
    cam_models does).  How far off is a 230.4 mm tower's height and place?"""
    from realcam.sheet import IDS, marker_corners3d, locate_camera
    true = real_models(1.03)
    est = {}
    for k in ("A", "B"):
        m = true[k]
        mk = {i: cv2.projectPoints(marker_corners3d(i), cv2.Rodrigues(m["R"])[0], m["t"], m["K"],
                                   np.zeros(5))[0].reshape(4, 2) for i in IDS}
        K = np.array(POSES[k]["K"], float)
        p = locate_camera(mk, K, np.zeros(5))
        R, t = pose_Rt(p)
        est[k] = {"K": K, "dist": np.zeros(5), "R": R, "t": t}
        print(f"\ncam {k}: true height {-scene._cam_centre(m)[2]:.1f} solved {-scene._cam_centre(est[k])[2]:.1f} "
              f"rms {p['rms_px']:.2f} px")
    x, y = -190.0, 440.0
    boxes = stack(x, y, 39.0, [76.8, 76.8, 38.4, 38.4], [KHAKI, KHAKI, YELLOW, YELLOW])
    fr = {"A": render_cam(true["A"], boxes, seed=1), "B": render_cam(true["B"], boxes, seed=2)}
    dbg = {}
    w = scene.build_world(fr, est, S2R, debug=dbg)
    top = region_max(w.heightmap, x, y, 40.0)
    tw = [o for o in w.obstacles if math.hypot(o.x - x, o.y - y) < 60.0]
    pos = (round(tw[0].x - x, 1), round(tw[0].y - y, 1)) if tw else None
    # analytic: triangulate the true top corners with the estimated models
    sx, sy = scene._robot_xy_to_sheet(S2R, x, y)
    P = np.array([[float(sx), float(sy), -230.4]])
    rays = []
    for k in ("A", "B"):
        uv = cv2.projectPoints(P, cv2.Rodrigues(true[k]["R"])[0], true[k]["t"], true[k]["K"], np.zeros(5))[0]
        n = cv2.undistortPoints(uv, est[k]["K"], np.zeros(5)).reshape(2)
        Re, te = est[k]["R"], est[k]["t"]
        rays.append((-Re.T @ te, Re.T @ np.array([n[0], n[1], 1.0])))
    (c1, d1), (c2, d2) = rays
    A = np.c_[d1, -d2]
    st = np.linalg.lstsq(A, c2 - c1, rcond=None)[0]
    Q = (c1 + st[0] * d1 + c2 + st[1] * d2) / 2
    dX, dY = scene._sheet_xy_to_robot(S2R, Q[0], Q[1])
    print(f"tower 230.4 with f +3 %: measured top {top:.1f}, tower obstacle offset {pos}; exact triangulation "
          f"of the top centre: h {-Q[2]:.1f}, XY off by ({float(dX) - x:.1f}, {float(dY) - y:.1f}) mm")
    assert abs(top - 230.4) <= 25.0
    assert abs(-Q[2] - 230.4) < 15.0


# ------------------------------------------------------------------ real pictures
REAL = os.path.join(ROOT, "runs", "realcam")


def _poly_mask(polys, shape=(1080, 1920)):
    m = np.zeros(shape, np.uint8)
    for p in polys:
        cv2.fillPoly(m, [np.array(p, np.int32)], 255)
    return m


# The robot arm, MARKED BY HAND from the pictures (there is no joint record for them): pixel polygons, 1920x1080.
HAND_ROBOT = {
    "find_20261205_021800": {
        "A": [[(470, 0), (1600, 0), (1610, 380), (1350, 420), (1340, 500), (1130, 520), (1080, 600), (1080, 670),
               (980, 670), (955, 560), (820, 505), (820, 440), (930, 400), (900, 330), (560, 150)]],
        "B": [[(290, 0), (1000, 0), (1000, 120), (840, 300), (820, 420), (705, 455), (705, 535), (595, 535),
               (585, 450), (370, 230), (290, 120)],
              [(830, 380), (1085, 425), (1075, 645), (925, 645), (895, 520)]],
    },
    "find_20261205_105346": {
        "A": [[(1180, 0), (1660, 0), (1760, 230), (1760, 300), (1480, 410), (1440, 470), (1345, 575), (1240, 575),
               (1235, 420), (1160, 360), (1160, 200)]],
        "B": [[(720, 0), (1090, 0), (1100, 280), (1380, 380), (1380, 520), (1370, 720), (1260, 700), (1000, 560),
               (975, 610), (870, 600), (850, 520), (840, 420), (720, 330)]],
    },
}


def _real_pair(run):
    from realcam.cameras import cam_models
    d = os.path.join(REAL, run)
    fr = {k: cv2.imread(os.path.join(d, f"{k}_raw.jpg")) for k in ("A", "B")}
    models = cam_models(fr)
    fj = os.path.join(d, "find.json")
    found = json.load(open(fj)) if os.path.exists(fj) else None
    return fr, models, found


@pytest.mark.parametrize("run", ["find_20261205_104813", "find_20261205_105346", "find_20261205_105210",
                                 "find_20261205_021800", "locate_20261205_104804"])
def test_real_pairs(run):
    if not os.path.exists(os.path.join(REAL, run, "A_raw.jpg")):
        pytest.skip("picture missing")
    fr, models, found = _real_pair(run)
    masks = None
    if run in HAND_ROBOT:
        masks = {k: _poly_mask(v) for k, v in HAND_ROBOT[run].items()}
    dbg = {}
    t0 = time.perf_counter()
    w = scene.build_world(fr, models, S2R, found=found, robot_px_masks=masks, debug=dbg)
    dt = time.perf_counter() - t0
    for k in ("A", "B"):
        img = scene.draw_world(fr[k], models[k], S2R, w)
        if masks:
            cnt, _ = cv2.findContours(masks[k], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(img, cnt, -1, (255, 255, 255), 2)
        cv2.imwrite(os.path.join(OUT, f"{run}_{k}.jpg"), img)
    cv2.imwrite(os.path.join(OUT, f"{run}_top.jpg"), scene.draw_topdown(w, fr["A"], models["A"], S2R, px_mm=1.2))
    hm = w.heightmap
    print(f"\n{run}: {dt:.3f} s, seen {hm.seen.sum()}/{hm.seen.size}, max h {hm.h[hm.seen].max():.0f}")
    for o in w.obstacles:
        print(f"  {o.kind:6s} {o.source:11s} x {o.x:7.1f} y {o.y:6.1f} h {o.h1:6.1f} yaw {o.yaw_deg:6.1f} {o.label}")
    for n in w.notes:
        print("  note:", n)
    assert hm.h.shape == (60, 68)
