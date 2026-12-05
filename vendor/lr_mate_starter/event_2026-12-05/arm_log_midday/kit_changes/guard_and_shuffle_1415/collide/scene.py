"""What is standing on or above the table, from the two pole cameras A and B (agent SCENE, collide/SPEC.md part 2).

Webcams are NOT a safety-rated device.  This is a helper that refuses obviously bad moves; the deadman, T1 speed and
the e-stop stay the real protection.

How it works (geometry, not colour, decides "is something there"):
  1. Each camera's picture (shrunk to CFG["work_scale"]) is divided by a smooth "sheet white" field and a
     per-channel black point (from the markers' ink) so paper and ink read alike in both cameras, then mapped onto
     the table plane (h = 0) on a 2.5 mm grid "G0" (sheet frame).  Off the sheet each camera is also divided by its
     OWN bare-plate field (brushed aluminium mirrors the room differently into each camera).
  2. Per camera, every G0 point (= one camera RAY, named by where it meets the table) gets a label:
       BARE    the two views agree there and the view fits the table (the print / the camera's own plate);
       WEAK    the same, but on plain paper with no ink within 15 mm: nothing proves the ray reaches the paper
               (a white brick on white paper looks exactly like this);
       FG      the views disagree and this camera does not see the table there (on the sheet: its view fits the
               print worse; off it: its view differs from its plate), or both see the same non-table look joined
               to such a place (the uniform core of an object).  Flat things (shadows, stickers) agree between the
               views, so they never become FG on their own;
       UNK     the robot (projected capsules, or a mask drawn by hand), off the plate (floor), out of the picture.
  3. Carving on an (X, Y, h) grid in ROBOT mm (10 mm cells, 5 mm levels): the ray of camera c through voxel
     (x, y, h) meets the table at  nadir_c + (p - nadir_c) * Hc / (Hc - h)  (an affine map per level).  A voxel is
     FREE if a ray through it is BARE (or WEAK while no ray through it is FG), OCCUPIED if no ray frees it and one is
     FG, or if it is a SURFACE (below), UNJUDGED otherwise.
  4. Plane sweep (2.5 mm levels): both pictures warped onto the horizontal plane at h and correlated in 22 mm
     windows (gain-proof NCC), only where both views have texture in two directions (studs, corners: one straight
     edge agrees with any parallel edge and proves nothing) and no ray demonstrably reaches the print there (the
     65 mm marker grid "agrees" with itself ~100 mm up).  Two views make a loose hull (it over-reads a 64 mm wide
     brick's top by up to ~90 mm), so each cell's top is the strongest surface level within +-20 mm (ties: the
     highest), not the hull: a brick's 32 mm stud pitch makes weaker look-alikes ~50 mm above and below.
  5. Columns that stand on the table (occupied just above min_h, or a surface below seed_max_h) form blobs; each
     cell's height = min(hull top, measured top + pad); cells of a blob with no texture of their own take the
     blob's highest measured top; a blob with no measured top keeps its hull top, or hmax if it runs into what
     the cameras cannot judge.
  6. Top faces that fit a 128 x 64 brick or a 60 mm cube become Obstacles (kind brick / cube / tower, source
     "carve") with the best stack of 38.4 / 76.8 mm levels the kit allows; realcam.find's colour finds become
     Obstacles too and are raised to towers by the map.

What it can judge: rays that meet the A3 sheet or the aluminium plate round it (CFG["plate_sheet"], measured from the
5 Dec pictures, good to about 15 mm).  Over the plate that is every voxel up to roughly 240 mm (near the robot base)
to 420 mm (sheet centre, camera side); higher voxels' rays land on the floor.  A column whose voxels from min_h up to
CFG["seen_req_h"] are not all judged is `seen` False (off the plate, near its edges, under or behind the arm).
Floating things above the judged height (a hand from above) are NOT in this map: that is LiveWatch's job.
Known weak spots (5 Dec): white-on-white pieces are found only in part (their shaded sides, a hidden marker);
stereo needs texture, so a plain-topped piece's height may fall back to the hull (over-read).

Frames: robot X, Y (mm) and h = mm above the sheet (collide/types.py).  Sheet frame: x right, y down the sheet,
z INTO the table (h = -z).  Sheet2Robot maps sheet XY <-> robot XY.

Nothing here commands the robot.
"""
from __future__ import annotations

import itertools
import math
import time
from typing import Dict, List, Optional, Sequence

import cv2
import numpy as np

from .types import SHEET_Z_WORLD, Capsule, HeightMap, MoveCheck, Obstacle, World

# Every tunable number in one place (pass cfg={...} to override for one call).
CFG = {
    "work_scale": 0.5,              # 1920x1080 -> 960x540 working pictures
    "g0_mm": 2.5,                   # table-plane grid (labels)
    "g0_box": [-170.0, -350.0, 570.0, 480.0],   # sheet x0, y0, x1, y1 of that grid
    "fine_div": 4,                  # carve/sweep grid = cell / fine_div (2.5 mm)
    "hstep": 5.0,                   # level spacing of the carve (mm)
    "sweep_sub": 2,                 # plane-sweep levels per carve level (2.5 mm: a top halfway between two
                                    # levels must still line up)
    # judgeable surface: the aluminium plate round the sheet, SHEET mm (x right, y down).  From the 5 Dec pictures
    # (rectified views): plate edges at sheet x -65 / 485, bottom y 395; it runs under the robot base at the top.
    "plate_sheet": [[-65.0, -330.0], [485.0, -330.0], [485.0, 395.0], [-65.0, 395.0]],
    "sheet_inset_mm": 0.0,          # (the sheet model reaches the paper's edge; sheet_edge_band_mm is not judged)
    "sheet_edge_band_mm": 5.0,
    "plain_mm": 15.0,
    "plate_inset_mm": 8.0,
    # labels
    "tol_px": 1,                    # two-view / model slack: +-tol_px G0 pixels (2.5 mm)
    "incons_thr": 0.14,             # colour difference (paper = 1.0) that counts as "the views disagree"
    "culprit_margin": 0.05,
    "mis_lo": 0.10,                 # a camera with misfit under this sees the table (when the views disagree)
    "mis_hi": 0.22,                 # "clearly not the table"
    "mis_join": 0.08,
    "join_dark": 0.8,               # both views agree on a non-table look at least this strong, touching FG -> FG
    "chroma_w": 1.0,                # weight of colour in the misfit (paper, ink and plate are grey)
    "dark_thr": 0.30,               # darker than this (paper = 1) cannot be a shadow on the table
    "plate_tol": 0.12,              # plate: brightness within +-this of the camera's own plate field is plate
    "plate_fg_mis": 0.03,           # off the sheet, where the views disagree, a camera whose plate misfit is over
                                    # this is blocked (bare plate is 0 to 0.02 after its own plate field)
    "single_thr": 0.30,             # one view only (the other is hidden by the robot), on the sheet
    "fill_hole_mm2": 160.0 * 160.0, # close holes in a camera's FG blobs up to this area (white tops on white paper)
    "fg_dilate_px": 1,
    "robot_dilate_px": 6,           # grow the projected robot by this (working px), plus robot_margin_mm on capsules
    "robot_margin_mm": 20.0,
    "robot_voxel_margin_mm": 25.0,  # voxels this close to a capsule are the robot, not an obstacle
    # carve
    "touch_box": {"x": [-510.0, 160.0], "y": [150.0, 745.0]},
    "cell": 10.0,
    "hmax": 560.0,
    "min_h": 15.0,                  # columns lower than this are flat (paper, cables, sheet edge): 0
    "seen_req_h": 150.0,            # judged from the table up to this height, or the column is `seen` False
    "min_blob_cells": 2,
    "stand_band_mm": 20.0,          # "standing on the table" = occupied over min_h .. min_h + this
    "stand_frac": 0.6,
    "seed_max_h": 100.0,            # a surface alone (no hull below it) makes a blob only up to this height
    "top_pad_mm": 3.0,              # added to the measured top (studs, rounding)
    # plane sweep (height of each blob)
    "sw_ncc": 0.85,
    "sw_tex_blur_k": 0.5,           # (the blur lowers the brightness spread: scale the texture gate)
    "sw_blur_px": 1.0,              # (working px) blur before the sweep
    "sw_corner_thr": 0.012,         # smaller structure-tensor eigenvalue, as an RMS slope per 2.5 mm
    "print_ncc": 0.8,
    "print_win": 15,                # (G0 px) wider than the sweep window seen from above               # a camera's view correlating this well with the print sees the sheet there                  # windowed correlation of the two views' brightness on the plane (gain-proof)
    "sw_tex_thr": 0.015,            # and both windows need texture: std of brightness (paper = 1) and RMS slope
                                    # per 2.5 mm across the slide direction, both over this
    "sw_win": 9,                    # NCC window (fine px, 22 mm): wider than half the 32 mm stud pitch
    "sw_rival_cells": 4,
    "sw_local_cells": 5,            # the local top of a cell looks at agreeing texture within +-2 cells
    "sw_min_px": 14,                # fine pixels (2.5 mm) of agreeing texture that make a surface
    "sw_peak_frac": 0.95,           # local top = the strongest surface level nearby (ties: the highest).  A
                                    # brick's 32 mm stud pitch makes weaker look-alikes ~50 mm above and below
    # objects
    "levels": {"yellow_2x4": 38.4, "khaki_tall_2x4": 76.8},
    "kit": {38.4: 2, 76.8: 2},      # bricks that exist (5 Dec): a stack cannot use more than these
    "brick_mm": [128.0, 64.0],
    "brick_tol_mm": 22.0,
    "cube_mm": 60.0,
    "cube_tol_mm": 15.0,
    "tower_search_mm": 0.0,
}

KIND_HEIGHT = {"yellow_2x4": 38.4, "khaki_tall_2x4": 76.8}
KIND_FOOTPRINT = {"yellow_2x4": (128.0, 64.0), "khaki_tall_2x4": (128.0, 64.0)}

BARE, FG, UNK, WEAK = 1, 2, 0, 3        # WEAK: bare, but on plain paper (nothing in the view to prove it)
_SHEET_TEX: Dict[float, np.ndarray] = {}


def _cfg(cfg):
    return {**CFG, **(cfg or {})}


# ------------------------------------------------------------------ frames
def _M_sheet_to_robot(s2r) -> np.ndarray:
    """3x3: (sx, sy, 1) -> (X, Y, 1).  robot = Rot(phi) @ [sx, -sy] + t."""
    c, s = math.cos(s2r.phi), math.sin(s2r.phi)
    return np.array([[c, s, s2r.t[0]], [s, -c, s2r.t[1]], [0.0, 0.0, 1.0]])


def _M_robot_to_sheet(s2r) -> np.ndarray:
    return np.linalg.inv(_M_sheet_to_robot(s2r))


def _robot_xy_to_sheet(s2r, X, Y):
    M = _M_robot_to_sheet(s2r)
    X, Y = np.asarray(X, float), np.asarray(Y, float)
    return M[0, 0] * X + M[0, 1] * Y + M[0, 2], M[1, 0] * X + M[1, 1] * Y + M[1, 2]


def _sheet_xy_to_robot(s2r, sx, sy):
    M = _M_sheet_to_robot(s2r)
    sx, sy = np.asarray(sx, float), np.asarray(sy, float)
    return M[0, 0] * sx + M[0, 1] * sy + M[0, 2], M[1, 0] * sx + M[1, 1] * sy + M[1, 2]


def _robot_yaw_to_sheet(s2r, yaw_deg):
    return math.degrees(s2r.phi) - float(yaw_deg)       # the mirror makes this its own inverse


def _cam_centre(model) -> np.ndarray:
    R = np.asarray(model["R"], float)
    return -R.T @ np.asarray(model["t"], float).reshape(3)


def _K_work(model, scale):
    K = np.asarray(model["K"], float).copy()
    K[:2] *= scale
    return K


def _plane_H(K, R, t, h=0.0):
    """Sheet plane z = -h, (sx, sy, 1) -> image pixel (homogeneous)."""
    R = np.asarray(R, float)
    t = np.asarray(t, float).reshape(3)
    return K @ np.c_[R[:, 0], R[:, 1], t - h * R[:, 2]]


def _project(model, scale, P_sheet):
    """N x 3 sheet points -> N x 2 pixels (at `scale` of the model's size) and camera depth."""
    K = _K_work(model, scale)
    R = np.asarray(model["R"], float)
    t = np.asarray(model["t"], float).reshape(3)
    P = np.asarray(P_sheet, float).reshape(-1, 3)
    pc = P @ R.T + t
    z = pc[:, 2]
    dist = np.asarray(model.get("dist", np.zeros(5)), float).ravel()
    if np.any(np.abs(dist) > 1e-12):
        uv = cv2.projectPoints(P, cv2.Rodrigues(R)[0], t, K, dist)[0].reshape(-1, 2)
    else:
        zz = np.where(np.abs(z) < 1e-6, 1e-6, z)
        uv = (pc[:, :2] / zz[:, None]) * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]
    return uv, z


def _caps_to_sheet(caps: Sequence[Capsule], s2r):
    """WORLD capsules -> [(p0_sheet, p1_sheet, r)], h = Z - SHEET_Z_WORLD, z_sheet = -h."""
    out = []
    for c in caps or ():
        ends = []
        for p in (c.p0, c.p1):
            p = np.asarray(p, float)
            sx, sy = _robot_xy_to_sheet(s2r, p[0], p[1])
            ends.append(np.array([float(sx), float(sy), -(p[2] - SHEET_Z_WORLD)]))
        out.append((ends[0], ends[1], float(c.r)))
    return out


def robot_mask(shape, model, s2r, caps: Sequence[Capsule], scale: float, margin_mm: float, dilate_px: int):
    """Projected capsules (each a swept sphere drawn as thick lines + discs), dilated.  uint8 0/255, `shape` =
    the picture size at `scale`."""
    H, W = shape[:2]
    m = np.zeros((H, W), np.uint8)
    f = float(_K_work(model, scale)[0, 0])
    for p0, p1, r in _caps_to_sheet(caps, s2r):
        n = max(2, int(np.linalg.norm(p1 - p0) / max(5.0, r)) + 2)
        pts = np.linspace(p0, p1, n)
        uv, z = _project(model, scale, pts)
        ok = z > 1.0
        for i in range(n):
            if ok[i]:
                rad = int(math.ceil(f * (r + margin_mm) / z[i]))
                cv2.circle(m, (int(round(uv[i, 0])), int(round(uv[i, 1]))), rad, 255, -1)
        for i in range(n - 1):
            if ok[i] and ok[i + 1]:
                rad = int(math.ceil(f * (r + margin_mm) / min(z[i], z[i + 1])))
                cv2.line(m, tuple(int(round(v)) for v in uv[i]), tuple(int(round(v)) for v in uv[i + 1]), 255,
                         2 * rad)
    if dilate_px > 0:
        m = cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * dilate_px + 1, 2 * dilate_px + 1)))
    return m


def _box_corners_sheet(x, y, size, yaw_deg, h0, h1, s2r):
    """8 corners (sheet frame) of a robot-frame box (first 4 = top)."""
    a = math.radians(yaw_deg)
    c, s = math.cos(a), math.sin(a)
    pts = []
    for h in (h1, h0):
        for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            lx, ly = dx * size[0] / 2, dy * size[1] / 2
            sx, sy = _robot_xy_to_sheet(s2r, x + c * lx - s * ly, y + s * lx + c * ly)
            pts.append([float(sx), float(sy), -h])
    return np.array(pts)


def _obstacle_corners_sheet(o: Obstacle, s2r):
    size = (o.size[0], o.size[1]) if o.shape == "box" else (o.size[0], o.size[0])
    return _box_corners_sheet(o.x, o.y, size, o.yaw_deg, o.h0, o.h1, s2r)


def known_mask(shape, model, s2r, known: Sequence[Obstacle], scale: float, grow_px: int = 2):
    m = np.zeros(shape[:2], np.uint8)
    for o in known or ():
        uv, z = _project(model, scale, _obstacle_corners_sheet(o, s2r))
        if np.all(z > 1.0):
            cv2.fillConvexPoly(m, cv2.convexHull(np.round(uv).astype(np.int32)), 255)
    if grow_px > 0 and m.any():
        m = cv2.dilate(m, np.ones((2 * grow_px + 1, 2 * grow_px + 1), np.uint8))
    return m


def _sheet_texture(ppm: float = 4.0):
    """The printed sheet as float 0 (ink) .. 1 (paper), ppm px per mm, cached."""
    if ppm not in _SHEET_TEX:
        from realcam.sheet import render_sheet
        _SHEET_TEX[ppm] = cv2.cvtColor(render_sheet(ppm), cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0
    return _SHEET_TEX[ppm]


def _poly_inside(sx, sy, poly):
    path = np.asarray(poly, float)
    inside = np.zeros(np.shape(sx), bool)
    j = len(path) - 1
    for i in range(len(path)):
        xi, yi = path[i]
        xj, yj = path[j]
        cond = (yi > sy) != (yj > sy)
        with np.errstate(divide="ignore", invalid="ignore"):
            xint = (xj - xi) * (sy - yi) / (yj - yi + 1e-12) + xi
        inside ^= cond & (sx < xint)
        j = i
    return inside


def _fill_holes(m: np.ndarray, max_area_px: float) -> np.ndarray:
    """Fill holes (background areas not connected to the border) up to max_area_px."""
    inv = (~m).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(inv, connectivity=4)
    out = m.copy()
    H, W = m.shape
    for k in range(1, n):
        x, y, w, h, a = st[k]
        if x == 0 or y == 0 or x + w >= W or y + h >= H or a > max_area_px:
            continue
        out[lab == k] = True
    return out


# ------------------------------------------------------------------ the table-plane grid
class _G0:
    """Grid on the table plane, sheet frame: pixel (i, j) centre = (x0 + i g, y0 + j g)."""

    def __init__(self, cfg):
        x0, y0, x1, y1 = cfg["g0_box"]
        self.g = float(cfg["g0_mm"])
        self.x0, self.y0 = x0, y0
        self.W = int(round((x1 - x0) / self.g)) + 1
        self.H = int(round((y1 - y0) / self.g)) + 1
        self.A = np.array([[self.g, 0, x0], [0, self.g, y0], [0, 0, 1.0]])     # pixel -> sheet
        sx, sy = np.meshgrid(x0 + self.g * np.arange(self.W), y0 + self.g * np.arange(self.H))
        self.sx, self.sy = sx, sy
        from realcam.sheet import SHEET_H, SHEET_W
        ins = cfg["sheet_inset_mm"]
        self.on_sheet = (sx > ins) & (sx < SHEET_W - ins) & (sy > ins) & (sy < SHEET_H - ins)
        poly = np.asarray(cfg["plate_sheet"], float)
        pi = cfg["plate_inset_mm"]
        c = poly.mean(0)
        shrunk = c + (poly - c) * (1 - 2 * pi / max(np.ptp(poly[:, 0]), np.ptp(poly[:, 1])))
        self.on_plate = _poly_inside(sx, sy, shrunk) | self.on_sheet
        # the paper's edge (and the pose error there) is judged by nobody: a thin band
        eb = cfg["sheet_edge_band_mm"]
        near_x = (np.abs(sx) < eb) | (np.abs(sx - SHEET_W) < eb)
        near_y = (np.abs(sy) < eb) | (np.abs(sy - SHEET_H) < eb)
        in_x = (sx > -eb) & (sx < SHEET_W + eb)
        in_y = (sy > -eb) & (sy < SHEET_H + eb)
        self.edge = (near_x & in_y) | (near_y & in_x)
        self.on_sheet &= ~self.edge
        # sheet model (1 paper, 0 ink), area-averaged onto this grid
        ppm = 4.0
        tex = _sheet_texture(ppm)
        small = cv2.resize(tex, None, fx=1.0 / (ppm * self.g), fy=1.0 / (ppm * self.g), interpolation=cv2.INTER_AREA)
        sh = np.ones((self.H, self.W), np.float32)
        i0, j0 = int(round(-x0 / self.g)), int(round(-y0 / self.g))
        hh, ww = small.shape
        sh[j0:j0 + hh, i0:i0 + ww] = small[: self.H - j0, : self.W - i0]
        self.model = cv2.GaussianBlur(sh, (3, 3), 0.6)
        self.ink_core = (cv2.erode(self.model, np.ones((3, 3), np.uint8)) < 0.05) & self.on_sheet
        self.paper_core = (cv2.erode(self.model, np.ones((5, 5), np.uint8)) > 0.98) & self.on_sheet
        # plain paper: no ink within plain_mm and not within 12 mm of the paper's edge.  A BARE claim there is
        # unverified (nothing printed in the view to prove the ray reaches the paper): WEAK
        m = int(round(cfg["plain_mm"] / self.g))
        self.plain = ((cv2.erode(self.model, np.ones((2 * m + 1, 2 * m + 1), np.uint8)) > 0.9) & (sx > 12) &
                      (sx < SHEET_W - 12) & (sy > 12) & (sy < SHEET_H - 12))


# ------------------------------------------------------------------ one camera
class _Cam:
    def __init__(self, name, img, model, s2r, cfg, g0: _G0, robot_caps=None, robot_px_mask=None):
        self.name, self.model, self.cfg = name, model, cfg
        sc = float(cfg["work_scale"])
        self.scale = sc
        H0, W0 = img.shape[:2]
        self.full_size = (W0, H0)
        W, H = int(round(W0 * sc)), int(round(H0 * sc))
        self.W, self.H = W, H
        small = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA) if sc != 1.0 else img.copy()
        self.K = _K_work(model, sc)
        self.R = np.asarray(model["R"], float)
        self.t = np.asarray(model["t"], float).reshape(3)
        self.C = _cam_centre(model)
        self.Hc = float(-self.C[2])                       # camera height above the sheet
        dist = np.asarray(model.get("dist", np.zeros(5)), float).ravel()
        if np.any(np.abs(dist) > 1e-12):                  # work in an undistorted picture
            small = cv2.undistort(small, self.K, dist)
        # robot (UNKNOWN), from capsules and/or a full-size pixel mask
        rm = np.zeros((H, W), np.uint8)
        if robot_caps:
            rm |= robot_mask((H, W), model, s2r, robot_caps, sc, cfg["robot_margin_mm"], cfg["robot_dilate_px"])
        if robot_px_mask is not None:
            pm = (np.asarray(robot_px_mask) > 0).astype(np.uint8) * 255
            pm = cv2.resize(pm, (W, H), interpolation=cv2.INTER_NEAREST)
            if cfg["robot_dilate_px"] > 0:
                k = 2 * cfg["robot_dilate_px"] + 1
                pm = cv2.dilate(pm, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
            rm |= pm
        self.robot = rm
        self.has_robot = bool(rm.any())
        self.H0 = _plane_H(self.K, self.R, self.t, 0.0)              # sheet -> work pixel
        self._normalise(small.astype(np.float32), g0)
        # onto the table plane grid
        M = self.H0 @ g0.A
        n0 = cv2.warpPerspective(self.blur, M, (g0.W, g0.H), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_CONSTANT, borderValue=(-1.0, -1.0, -1.0))
        r0 = cv2.warpPerspective(self.robot, M, (g0.W, g0.H), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_NEAREST,
                                 borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        self.valid0 = (n0[..., 0] >= 0) & (r0 == 0)
        self.robot0 = r0 > 0
        n0 = np.maximum(n0, 0.0)
        # per-channel black point: the markers' ink is lifted and tinted differently in each camera (flare, the
        # camera's own processing), which puts a colour cast on everything darker than paper.  Map ink -> grey.
        ink = (g0.ink_core & self.valid0)
        pap = (g0.paper_core & self.valid0)
        self.ink_rgb = None
        if ink.sum() > 50 and pap.sum() > 200:
            ik = np.median(n0[ink], axis=0)
            pp = np.median(n0[pap], axis=0)
            if np.all(pp - ik > 0.15):
                tgt = float(ik.mean())
                a = (1.0 - tgt) / (pp - ik)
                b = tgt - a * ik
                a, b = a.astype(np.float32), b.astype(np.float32)
                self.n = self.n * a + b
                self.blur = self.blur * a + b
                n0 = np.where((n0[..., :1] > 0), n0 * a + b, n0)
                self.ink_rgb = ik
        self.n0 = np.maximum(n0, 0.0).astype(np.float32)
        # what the plane sweep compares: brightness, blurred so that a top halfway between two 5 mm levels
        # still correlates (the views slide ~1.6 mm apart per 2.5 mm of height)
        g1 = self.n.mean(axis=2).astype(np.float32)
        self.gray = cv2.GaussianBlur(g1, (0, 0), float(cfg["sw_blur_px"]))
        # "corner-ness" at about 2.5 mm per pixel (half the working size, before that blur): the smaller eigenvalue
        # of the structure tensor over ~22 mm.  One straight edge has none; stud rings and corners do.
        g2 = cv2.resize(g1, (self.W // 2, self.H // 2), interpolation=cv2.INTER_AREA)
        gx = cv2.Sobel(g2, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(g2, cv2.CV_32F, 0, 1, ksize=3)
        bw = (int(cfg["sw_win"]),) * 2
        ixx, iyy, ixy = cv2.blur(gx * gx, bw), cv2.blur(gy * gy, bw), cv2.blur(gx * gy, bw)
        self.corner = ((ixx + iyy) * 0.5 - np.sqrt(((ixx - iyy) * 0.5) ** 2 + ixy * ixy)).astype(np.float32)

    def H_level(self, h, A_grid, half=False):
        H = _plane_H(self.K, self.R, self.t, h) @ A_grid
        return np.diag([0.5, 0.5, 1.0]) @ H if half else H

    def _normalise(self, img, g0: _G0):
        """Divide by a smooth 'sheet white' field (quadratic per channel, fitted on bare paper at quarter size) so
        both cameras read paper as 1.0 whatever their exposure and white balance."""
        H, W = self.H, self.W
        q = 4
        w4, h4 = max(8, W // q), max(8, H // q)
        img4 = cv2.resize(img, (w4, h4), interpolation=cv2.INTER_AREA)
        S = np.diag([w4 / W, h4 / H, 1.0])
        # paper model in the quarter picture: sheet texture warped, eroded (ink-free paper only)
        ppm = 1.0
        tex = _sheet_texture(ppm)
        Ht = S @ self.H0 @ np.diag([1 / ppm, 1 / ppm, 1.0])
        mdl = cv2.warpPerspective(tex, Ht, (w4, h4), flags=cv2.INTER_LINEAR, borderValue=-1.0)
        inside = cv2.warpPerspective(np.ones_like(tex), Ht, (w4, h4), flags=cv2.INTER_NEAREST, borderValue=0.0)
        rob4 = cv2.resize(self.robot, (w4, h4), interpolation=cv2.INTER_NEAREST) > 0
        inside = cv2.erode(inside, np.ones((5, 5), np.uint8)) > 0
        paper = inside & (cv2.erode(mdl, np.ones((3, 3), np.uint8)) > 0.95) & ~rob4
        vv, uu = np.nonzero(paper)
        if len(vv) < 100:
            gain = np.percentile(img.reshape(-1, 3), 95, axis=0) + 1.0
            field4 = np.broadcast_to(gain, img4.shape).astype(np.float32)
            self.field_ok = False
        else:
            x, y = uu / w4 - 0.5, vv / h4 - 0.5
            A = np.c_[np.ones_like(x), x, y, x * x, x * y, y * y]
            gs = img4[vv, uu].mean(axis=1)
            keep = np.ones(len(x), bool)
            for _ in range(3):                       # drop objects / shadows on the paper, refit
                coef, *_ = np.linalg.lstsq(A[keep], gs[keep], rcond=None)
                keep = gs > 0.85 * (A @ coef)
                if keep.sum() < 50:
                    keep[:] = True
                    break
            # brightness: a smooth field (clipped to what it is on the paper, so it does not run away off the
            # sheet); colour: ONE gain per channel (a field per channel turns into a colour cast off the sheet)
            Xg, Yg = np.meshgrid(np.arange(w4) / w4 - 0.5, np.arange(h4) / h4 - 0.5)
            AA = np.stack([np.ones_like(Xg), Xg, Yg, Xg * Xg, Xg * Yg, Yg * Yg], -1)
            on = A[keep] @ coef
            lum = np.clip(AA @ coef, float(np.percentile(on, 2)), float(np.percentile(on, 98)))
            wb = np.median(img4[vv[keep], uu[keep]] / np.maximum(on, 1.0)[:, None], axis=0)
            field4 = (lum[..., None] * wb[None, None, :]).astype(np.float32)
            self.field_ok = True
        field = cv2.resize(np.maximum(field4, 8.0).astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR)
        self.n = img / field
        self.blur = cv2.GaussianBlur(self.n, (0, 0), 0.8)        # against aliasing on the 2.5 mm grids


# ------------------------------------------------------------------ per-camera ray labels on the table plane
def _plate_field(cam: _Cam, g0: _G0, cfg) -> np.ndarray:
    """Per camera, the bare plate's colour as a smooth field (quadratic per channel over the plate ring, refitted
    without what does not fit: bricks, cables, the robot base).  The plate is brushed aluminium: it mirrors the
    room differently into each camera, so each camera is compared with its own plate, never with the other's."""
    ring = g0.on_plate & ~g0.on_sheet & cam.valid0
    if ring.sum() < 300:
        return np.full(cam.n0.shape, 0.6, np.float32)
    jj, ii = np.nonzero(ring)
    step = max(1, len(jj) // 5000)
    jj, ii = jj[::step], ii[::step]
    x, y = g0.sx[jj, ii] / 500.0, g0.sy[jj, ii] / 500.0
    A = np.c_[np.ones_like(x), x, y, x * x, x * y, y * y]
    v = cam.n0[jj, ii]
    keep = np.ones(len(x), bool)
    for _ in range(4):
        coef, *_ = np.linalg.lstsq(A[keep], v[keep], rcond=None)
        r = v / np.maximum(A @ coef, 0.02)
        keep = np.all(np.abs(r - 1.0) < 0.3, axis=1)
        if keep.sum() < 100:
            keep[:] = True
            break
    X, Y = g0.sx / 500.0, g0.sy / 500.0
    AA = np.stack([np.ones_like(X), X, Y, X * X, X * Y, Y * Y], -1)
    f = AA @ coef
    lo, hi = np.percentile(A[keep] @ coef, 1, axis=0), np.percentile(A[keep] @ coef, 99, axis=0)
    return np.clip(f, np.maximum(lo, 0.03), hi).astype(np.float32)


def _misfit(cam: _Cam, g0: _G0, cfg, n_plate: np.ndarray):
    """How badly this camera's view of each table point fits what the table looks like there (0 = perfect).
    On the sheet: the printed pattern, after dividing by the local paper level (a shadow keeps the pattern, just
    darker), plus colour (paper and ink are grey) and plain darkness.  On the plate: this camera's own plate colour
    (n_plate = picture / plate field: 1.0 = bare plate)."""
    n = cam.n0
    g = n.mean(axis=2)
    chroma = (n.max(axis=2) - n.min(axis=2)) / (n.max(axis=2) + 0.05)
    k = 2 * cfg["tol_px"] + 1
    kt = np.ones((k, k), np.uint8)
    lw = cv2.GaussianBlur(cv2.dilate(g, np.ones((9, 9), np.uint8)), (0, 0), 3.0)
    gn = g / np.maximum(lw, 0.05)
    ink = 0.25
    e = ink + (1.0 - ink) * g0.model
    lo, hi = cv2.erode(e, kt), cv2.dilate(e, kt)
    pat = np.maximum(np.maximum(lo - gn - 0.05, gn - hi - 0.05), 0.0)
    dark = np.maximum(cfg["dark_thr"] - g, 0.0) * 2.0
    mis_sheet = pat + cfg["chroma_w"] * np.maximum(chroma - 0.12, 0.0) + dark
    gp = n_plate.mean(axis=2)
    cp = (n_plate.max(axis=2) - n_plate.min(axis=2)) / (n_plate.max(axis=2) + 0.05)
    mis_plate = np.maximum(np.abs(gp - 1.0) - cfg["plate_tol"], 0.0) + cfg["chroma_w"] * np.maximum(cp - 0.10, 0.0)
    return np.where(g0.on_sheet, mis_sheet, mis_plate).astype(np.float32)


def _labels(cams: Dict[str, _Cam], g0: _G0, cfg) -> Dict[str, dict]:
    names = list(cams)
    k = 2 * cfg["tol_px"] + 1
    kt = np.ones((k, k), np.uint8)
    mis, cmp_img = {}, {}
    for c in names:
        cam = cams[c]
        pf = _plate_field(cam, g0, cfg)
        npl = cam.n0 / pf
        mis[c] = _misfit(cam, g0, cfg, npl)
        # what the two views compare: sheet-normalised on the sheet, plate-normalised off it (x 0.8 so a bare
        # plate reads like light grey paper and the same thresholds apply)
        cmp_img[c] = np.where(g0.on_sheet[..., None], cam.n0, 0.8 * npl).astype(np.float32)
    out = {}
    gray = {c: cams[c].n0.mean(axis=2) for c in names}
    hole_px = cfg["fill_hole_mm2"] / (g0.g ** 2)
    for c in names:
        cc = cams[c]
        judge = cc.valid0 & g0.on_plate
        inc_fg = np.zeros((g0.H, g0.W), bool)
        edge_inc = np.zeros((g0.H, g0.W), bool)
        both = np.zeros((g0.H, g0.W), bool)
        agree_odd = np.zeros((g0.H, g0.W), bool)
        for o in names:
            if o == c:
                continue
            co = cams[o]
            valid = judge & co.valid0
            a, b = cmp_img[c], cmp_img[o]
            lo, hi = cv2.erode(b, kt), cv2.dilate(b, kt)
            d1 = np.maximum(np.maximum(lo - a, a - hi), 0.0).max(axis=2)
            lo2, hi2 = cv2.erode(a, kt), cv2.dilate(a, kt)
            d2 = np.maximum(np.maximum(lo2 - b, b - hi2), 0.0).max(axis=2)
            d = np.minimum(d1, d2)
            inc = (d > cfg["incons_thr"]) & valid
            edge_inc = inc.copy()
            # who is blocked?  On the sheet: the camera whose view does not fit the printed pattern (both when
            # close).  Off the sheet: a camera whose view differs at all from its own bare-plate look (a khaki
            # brick is only a little darker and browner than the plate to camera B on 5 Dec).
            culprit_sheet = (mis[c] >= mis[o] - cfg["culprit_margin"])
            culprit = np.where(g0.on_sheet, culprit_sheet, mis[c] > cfg["plate_fg_mis"])
            inc_fg |= inc & culprit
            # "not quite the table" in both: a misfit, or (on the sheet) darker than lit paper.  A shadow next to
            # an object joins it (a little extra footprint); a shadow on its own never counts.
            odd_c = (mis[c] > cfg["mis_join"]) | (g0.on_sheet & (gray[c] < cfg["join_dark"]))
            odd_o = (mis[o] > cfg["mis_join"]) | (g0.on_sheet & (gray[o] < cfg["join_dark"]))
            agree_odd |= valid & ~inc & odd_c & odd_o
            both |= valid
        fg = inc_fg.copy()
        # both views agree on a non-table look: FG only where it joins this camera's disagreeing FG (the core of a
        # uniform object), never on its own (a sticker, a flat dark patch)
        if agree_odd.any() and inc_fg.any():
            n, lab = cv2.connectedComponents((agree_odd | inc_fg).astype(np.uint8), connectivity=8)
            keep = np.zeros(n, bool)
            keep[np.unique(lab[inc_fg])] = True
            keep[0] = False
            fg |= keep[lab]
        # one view only (the other is hidden by the robot / out of its picture): on the sheet the pattern decides
        single = judge & ~both & g0.on_sheet
        fg |= single & (mis[c] > cfg["single_thr"])
        fg8 = cv2.morphologyEx(fg.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        fg = _fill_holes(fg8 > 0, hole_px)
        if cfg["fg_dilate_px"] > 0:
            kk = 2 * cfg["fg_dilate_px"] + 1
            fg = cv2.dilate(fg.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kk, kk))) > 0
        lab0 = np.zeros((g0.H, g0.W), np.uint8)                       # UNK
        lab0[judge & (both | g0.on_sheet)] = BARE                    # off the sheet one view cannot say bare
        lab0[(lab0 == BARE) & g0.plain] = WEAK
        lab0[g0.edge & judge] = np.where(edge_inc[g0.edge & judge], UNK, BARE)     # paper edge: never FG
        lab0[fg & judge & ~g0.edge] = FG
        lab0[cc.robot0] = UNK
        # the camera demonstrably sees the print here: its view correlates with the sheet's pattern around the point
        gm, gc = g0.model, gray[c]
        bw = (int(cfg["print_win"]),) * 2
        mm, mc = cv2.blur(gm, bw), cv2.blur(gc, bw)
        vm = np.maximum(cv2.blur(gm * gm, bw) - mm * mm, 0.0)
        vc = np.maximum(cv2.blur(gc * gc, bw) - mc * mc, 0.0)
        ncc = (cv2.blur(gm * gc, bw) - mm * mc) / np.sqrt(vm * vc + 1e-8)
        print_ok = (ncc > cfg["print_ncc"]) & (vm > 0.003) & g0.on_sheet & judge & ~fg
        out[c] = {"label": lab0, "misfit": mis[c], "cmp": cmp_img[c], "print_ok": print_ok.astype(np.uint8)}
    return out


# ------------------------------------------------------------------ public API (SPEC part 2)
def foreground(img, model, s2r, robot_caps: Optional[List[Capsule]] = None, known: Sequence[Obstacle] = (),
               other: Optional[tuple] = None, cfg: Optional[dict] = None, robot_px_mask=None) -> dict:
    """Per camera, in its own picture at the working size (key "scale"): {"fg": not bare sheet/table (something
    with height in front), "bare": sees the bare sheet/plate, "robot": projected capsules (dilated), "known":
    projected known obstacles, "state": 0 unknown / 1 bare / 2 fg}.

    The bare-table test needs a SECOND view (flat things agree between views): pass other=(img, model).  With one
    camera only, the printed-sheet model alone is used on the sheet (shadows may then count) and everything off the
    sheet is unknown."""
    cfg = _cfg(cfg)
    g0 = _G0(cfg)
    cams = {"_c": _Cam("_c", img, model, s2r, cfg, g0, robot_caps, robot_px_mask)}
    if other is not None:
        cams["_o"] = _Cam("_o", other[0], other[1], s2r, cfg, g0, robot_caps, None)
    lab0 = _labels(cams, g0, cfg)["_c"]["label"]
    cam = cams["_c"]
    M = np.linalg.inv(cam.H0 @ g0.A)                       # work pixel -> G0 pixel
    st = cv2.warpPerspective(lab0, M, (cam.W, cam.H), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_NEAREST,
                             borderValue=UNK)
    st[cam.robot > 0] = UNK
    kn = known_mask((cam.H, cam.W), model, s2r, known, cam.scale) > 0
    st[st == WEAK] = BARE
    return {"fg": st == FG, "bare": st == BARE, "robot": cam.robot > 0, "known": kn, "state": st,
            "scale": cam.scale}


class _Fine:
    """The carve / sweep grid in ROBOT mm: fine pixel (i, j) centre (X0 + i g, Y0 + j g); cell (ci, cj) of the
    height map = fine block [ci*f:(ci+1)*f, cj*f:(cj+1)*f]."""

    def __init__(self, box, cell, div, s2r):
        self.cell, self.f = float(cell), int(div)
        self.g = self.cell / self.f
        self.x0c, self.y0c = float(box["x"][0]), float(box["y"][0])
        self.nx = int(math.floor((box["x"][1] - box["x"][0]) / cell + 1e-6)) + 1
        self.ny = int(math.floor((box["y"][1] - box["y"][0]) / cell + 1e-6)) + 1
        self.W, self.H = self.nx * self.f, self.ny * self.f
        X0 = self.x0c - cell / 2 + self.g / 2
        Y0 = self.y0c - cell / 2 + self.g / 2
        self.A_robot = np.array([[self.g, 0, X0], [0, self.g, Y0], [0, 0, 1.0]])
        self.A = _M_robot_to_sheet(s2r) @ self.A_robot             # fine pixel -> sheet (affine)

    def pool_any(self, m):
        return cv2.resize(m.view(np.uint8) * np.uint8(255), (self.nx, self.ny), interpolation=cv2.INTER_AREA) > 0

    def pool_sum(self, m):
        return m.reshape(self.ny, self.f, self.nx, self.f).sum(axis=(1, 3), dtype=np.int16)

    def cell_centres(self):
        return np.meshgrid(self.x0c + self.cell * np.arange(self.nx), self.y0c + self.cell * np.arange(self.ny))


def _ray_affine(cam: _Cam, g0: _G0, fine: _Fine, h: float) -> np.ndarray:
    """2x3: fine pixel -> G0 pixel where camera cam's ray through the voxel (fine pixel, level h) meets the table."""
    s = cam.Hc / (cam.Hc - h)
    T = np.array([[s, 0, (1 - s) * cam.C[0]], [0, s, (1 - s) * cam.C[1]], [0, 0, 1.0]])
    M = np.linalg.inv(g0.A) @ T @ fine.A
    return M[:2]


def _robot_voxels(caps, s2r, fine: _Fine, hs, margin):
    """(nh, ny, nx) bool: cell centres within r + margin of a capsule (those voxels are the robot itself)."""
    nh = len(hs)
    out = np.zeros((nh, fine.ny, fine.nx), bool)
    if not caps:
        return out
    XX, YY = fine.cell_centres()
    for c in caps:
        p0, p1 = np.asarray(c.p0, float), np.asarray(c.p1, float)
        h0, h1 = p0[2] - SHEET_Z_WORLD, p1[2] - SHEET_Z_WORLD
        R = float(c.r) + margin
        lo = np.array([min(p0[0], p1[0]) - R, min(p0[1], p1[1]) - R, min(h0, h1) - R])
        hi = np.array([max(p0[0], p1[0]) + R, max(p0[1], p1[1]) + R, max(h0, h1) + R])
        ix = np.nonzero((XX[0] >= lo[0]) & (XX[0] <= hi[0]))[0]
        iy = np.nonzero((YY[:, 0] >= lo[1]) & (YY[:, 0] <= hi[1]))[0]
        ik = np.nonzero((hs >= lo[2]) & (hs <= hi[2]))[0]
        if not len(ix) or not len(iy) or not len(ik):
            continue
        P = np.stack(np.meshgrid(hs[ik], YY[iy, 0], XX[0, ix], indexing="ij"), -1)[..., ::-1]   # x, y, h
        a = np.array([p0[0], p0[1], h0])
        d = np.array([p1[0], p1[1], h1]) - a
        L2 = float(d @ d)
        u = np.clip(((P - a) @ d) / L2, 0, 1) if L2 > 1e-9 else np.zeros(P.shape[:-1])
        dist = np.linalg.norm(P - (a + u[..., None] * d), axis=-1)
        sub = dist <= R
        out[np.ix_(ik, iy, ix)] |= sub
    return out


def _carve(cams, labs, g0, fine, hs, robot_vox, cfg):
    """Per level h (label levels hs, every hstep): each camera's ray label for every fine pixel (warpAffine of its
    table-plane label map).  Per sweep level (hstep / sweep_sub): both pictures warped onto the plane at that height
    and correlated (the plane sweep).  Per fine pixel:
      surface   both views textured (in two directions) and correlated there, no camera's ray demonstrably on the
                print, and no camera's ray bare on printed pattern or plate;
      occupied  (no ray bare and some ray FG) or a surface at this level or the sweep level above it;
      unjudged  no ray bare, none FG, no surface.
    Above seed_max_h the sweep only runs over columns no ray sees through (that is the only place a surface up
    there can change anything).  Returns occ, unj (nh, ny, nx) on label levels; surf_cnt (n2, ny, nx) and the
    fine surface masks on sweep levels hs2."""
    nh = len(hs)
    names = list(cams)
    sub = int(cfg["sweep_sub"])
    hstep = float(cfg["hstep"])
    hs2 = np.arange(nh * sub) * (hstep / sub)
    n2 = len(hs2)
    occ = np.zeros((nh, fine.ny, fine.nx), bool)
    unj = np.zeros((nh, fine.ny, fine.nx), bool)
    surf_cnt = np.zeros((n2, fine.ny, fine.nx), np.int16)
    good_all = [None] * n2
    win = int(cfg["sw_win"])
    bw = (win, win)
    kmin = int(math.ceil(cfg["min_h"] / hstep))
    empty = np.zeros((fine.H, fine.W), bool)
    # pass 1: ray labels per level
    lv = []
    for k in range(nh):
        h = hs[k]
        strong = np.zeros((fine.H, fine.W), bool)
        weak = np.zeros((fine.H, fine.W), bool)
        anyf = np.zeros((fine.H, fine.W), bool)
        sheet_seen = np.zeros((fine.H, fine.W), bool)
        for n, cam in cams.items():
            Mr = _ray_affine(cam, g0, fine, h)
            L = cv2.warpAffine(labs[n]["label"], Mr, (fine.W, fine.H),
                               flags=cv2.WARP_INVERSE_MAP | cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT,
                               borderValue=UNK)
            sheet_seen |= cv2.warpAffine(labs[n]["print_ok"], Mr, (fine.W, fine.H),
                                         flags=cv2.WARP_INVERSE_MAP | cv2.INTER_NEAREST,
                                         borderMode=cv2.BORDER_CONSTANT, borderValue=0) > 0
            strong |= L == BARE
            weak |= L == WEAK
            anyf |= L == FG
        lv.append((strong, weak, anyf, sheet_seen))
    # pass 2: the sweep (two pictures, correlated on the plane), only where it can matter: everywhere up to
    # seed_max_h (a white brick on white paper is found there), above that only round what stands on the table
    seed_k = int(cfg["seed_max_h"] / hstep) + 1
    band = range(kmin, min(nh, kmin + int(round(cfg["stand_band_mm"] / hstep)) + 1))
    st0 = np.mean([fine.pool_any(~lv[k][0] & lv[k][2]) for k in band], axis=0) >= cfg["stand_frac"]
    st0 = cv2.dilate(st0.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
    high_mask = np.kron(st0, np.ones((fine.f, fine.f), bool))
    rob_cache = {}
    surf_lv = [empty] * nh
    for k in range(kmin, nh):
        if len(names) < 2:
            break
        strong, weak, anyf, sheet_seen = lv[k]
        # no surface where a camera's ray demonstrably reaches the printed sheet (its view correlates with the
        # print around the landing point): the marker grid (65 mm pitch) would otherwise "agree" with itself.
        # A ray that reaches the table (BARE on print or plate) also wins over any match.
        base_ok = ~sheet_seen & ~strong
        if k > seed_k:
            base_ok &= high_mask
        rows = np.nonzero(base_ok.any(axis=1))[0]
        cols = np.nonzero(base_ok.any(axis=0))[0]
        if not len(rows):
            continue
        pad = win
        y0, y1 = max(0, rows[0] - pad), min(fine.H, rows[-1] + pad + 1)
        x0, x1 = max(0, cols[0] - pad), min(fine.W, cols[-1] + pad + 1)
        Asub = fine.A @ np.array([[1, 0, x0], [0, 1, y0], [0, 0, 1.0]])
        size = (x1 - x0, y1 - y0)
        for j in range(k * sub, k * sub + sub):
            hj = hs2[j]
            imgs, lms, ok = [], [], base_ok[y0:y1, x0:x1].copy()
            for cam in (cams[names[0]], cams[names[1]]):
                Hm = cam.H_level(hj, Asub)
                w = cv2.warpPerspective(cam.gray, Hm, size, flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR,
                                        borderMode=cv2.BORDER_CONSTANT, borderValue=-1.0)
                ok &= w >= 0
                if cam.has_robot:                # the robot's shadow on the plane moves ~3 mm per 5 mm: once per
                    key = (cam.name, k, y0, x0)  # label level is enough
                    if key not in rob_cache:
                        if len(rob_cache) > 8:
                            rob_cache.clear()
                        rob_cache[key] = cv2.warpPerspective(
                            cam.robot, Hm, size, flags=cv2.WARP_INVERSE_MAP | cv2.INTER_NEAREST,
                            borderMode=cv2.BORDER_CONSTANT, borderValue=255) == 0
                    ok &= rob_cache[key]
                imgs.append(w)
                lms.append(cv2.warpPerspective(cam.corner, np.diag([0.5, 0.5, 1.0]) @ Hm, size,
                                               flags=cv2.WARP_INVERSE_MAP | cv2.INTER_NEAREST,
                                               borderMode=cv2.BORDER_CONSTANT, borderValue=0.0))
            if not ok.any():
                continue
            ga, gb = imgs
            s3 = cv2.blur(np.dstack([ga, gb, ga * gb]), bw)          # (3 + 2 channels: fine in OpenCV 4 and 5)
            s2 = cv2.blur(np.dstack([ga * ga, gb * gb]), bw)
            ma, mb = s3[..., 0], s3[..., 1]
            va = np.maximum(s2[..., 0] - ma * ma, 0.0)
            vb = np.maximum(s2[..., 1] - mb * mb, 0.0)
            ncc = (s3[..., 2] - ma * mb) / np.sqrt(va * vb + 1e-8)
            # texture in BOTH directions (smaller eigenvalue of the structure tensor, precomputed per camera):
            # one straight edge (the sheet's edge, the plate's edge, a shadow's edge, a cable) agrees with any
            # other parallel edge at some height and proves nothing; studs and corners do
            lmin = np.minimum(lms[0], lms[1])
            sj_sub = ((ncc > cfg["sw_ncc"]) & (lmin > (8.0 * cfg["sw_corner_thr"]) ** 2) &
                      (np.minimum(va, vb) > (cfg["sw_tex_thr"] * cfg["sw_tex_blur_k"]) ** 2) & ok)
            if not sj_sub.any():
                continue
            sj = np.zeros((fine.H, fine.W), bool)
            sj[y0:y1, x0:x1] = sj_sub
            good_all[j] = sj
            surf_cnt[j] = fine.pool_sum(sj)
            surf_lv[k] = sj if surf_lv[k] is empty else (surf_lv[k] | sj)
    for k in range(nh):
        strong, weak, anyf, _ = lv[k]
        # a ray on printed pattern or plate frees the voxel; a ray on plain paper only if no other camera sees
        # something there (a white cube on white paper looks like plain paper to one camera)
        anyb = strong | (weak & ~anyf)
        sk = surf_lv[k]
        occ[k] = fine.pool_any((~anyb & anyf) | sk)
        unj[k] = fine.pool_any(~anyb & ~anyf & ~sk) & ~occ[k]
    for j in range(n2):
        if good_all[j] is None:
            good_all[j] = empty
    occ &= ~robot_vox
    unj &= ~robot_vox
    surf_cnt[np.repeat(robot_vox, sub, axis=0)] = 0
    return occ, unj, surf_cnt, good_all, hs2


def stack_fit(h_mm: float, levels: Sequence[float] = (38.4, 76.8), max_n: int = 12,
              have: Optional[Dict[float, int]] = None) -> dict:
    """Best combination of stacked levels for a measured height: {"n": {level: count}, "total", "err"}.
    have: how many of each level exist (the kit: 2 short, 2 tall); ties go to fewer pieces."""
    levels = sorted(set(float(v) for v in levels))
    have = CFG["kit"] if have is None else have
    best = None
    for counts in itertools.product(range(max_n + 1), repeat=len(levels)):
        if sum(counts) == 0 or sum(counts) > max_n:
            continue
        if any(c > have.get(l, max_n) for c, l in zip(counts, levels)):
            continue
        tot = sum(c * l for c, l in zip(counts, levels))
        key = (abs(tot - h_mm), sum(counts))
        if best is None or key < best[0]:
            best = (key, counts, tot)
    if best is None:                    # taller than the kit allows: say so with any counts
        return stack_fit(h_mm, levels, max_n, have={})
    _, counts, tot = best
    return {"n": {l: c for l, c in zip(levels, counts) if c}, "total": round(tot, 1), "err": round(tot - h_mm, 1)}


def _stack_text(fit: dict) -> str:
    names = {38.4: "short", 76.8: "tall", 60.0: "cube"}
    return " + ".join(f"{c} {names.get(l, f'{l:g} mm')}" for l, c in sorted(fit["n"].items(), reverse=True))


def carve(frames: dict, models: dict, s2r, robot_caps=None, cell=10.0, hmax=560.0, region=None,
          cfg: Optional[dict] = None, robot_px_masks: Optional[dict] = None, debug: Optional[dict] = None) -> HeightMap:
    """Two-view space carving + plane-sweep top measurement on an (X, Y, h) grid over the TOUCH box (region =
    {"x": [..], "y": [..]} robot mm).  Returns a HeightMap: h = top of whatever stands in the cell (0 = bare table),
    seen = False where the column could not be judged from the table up to CFG seen_req_h (off the plate, under or
    behind the arm, out of view).
    robot_px_masks: optional {"A": full-size bool/uint8 mask} marking the robot by hand (pictures with no joint
    record).  debug: a dict filled with intermediate results and timings."""
    cfg = _cfg(cfg)
    t0 = time.perf_counter()
    names = [n for n in ("A", "B") if n in frames and n in models and frames[n] is not None]
    names += [n for n in frames if n not in names and n in models and n != "wrist" and frames[n] is not None]
    g0 = _G0(cfg)
    cams = {n: _Cam(n, frames[n], models[n], s2r, cfg, g0, robot_caps, (robot_px_masks or {}).get(n))
            for n in names}
    t1 = time.perf_counter()
    labs = _labels(cams, g0, cfg)
    t2 = time.perf_counter()
    box = region or cfg["touch_box"]
    fine = _Fine(box, cell, cfg["fine_div"], s2r)
    hstep = float(cfg["hstep"])
    hs = np.arange(0.0, hmax + 1e-6, hstep)
    nh = len(hs)
    robot_vox = _robot_voxels(robot_caps, s2r, fine, hs, cfg["robot_voxel_margin_mm"])
    occ, unj, surf_cnt, good_all, hs2 = _carve(cams, labs, g0, fine, hs, robot_vox, cfg)
    n2 = len(hs2)
    step2 = hstep / int(cfg["sweep_sub"])
    k2 = np.arange(n2)[:, None, None]
    kmin2 = int(math.ceil(cfg["min_h"] / step2))
    t3 = time.perf_counter()
    kk = np.arange(nh)[:, None, None]
    kmin = int(math.ceil(cfg["min_h"] / hstep))
    blocked = occ | unj                                               # no camera sees the table through it
    # judged from the table up: first unjudged level -> `seen`
    uu = unj[kmin:]                                                   # below min_h everything is "flat" anyway
    first_unj = np.where(uu.any(axis=0), np.argmax(uu, axis=0) + kmin, nh)
    judged_to = np.where(first_unj > kmin, hs[np.minimum(first_unj, nh - 1)] - hstep / 2.0, 0.0)
    judged_to[first_unj >= nh] = hmax
    seen = judged_to >= min(cfg["seen_req_h"], hmax)
    # surfaces: agreeing texture near each cell, per level (window of sw_local_cells), local peaks over levels
    w = int(cfg["sw_local_cells"])
    LOC = np.zeros((n2, fine.ny, fine.nx), np.float32)
    for k in range(kmin2, n2):
        if surf_cnt[k].any():
            LOC[k] = cv2.boxFilter(surf_cnt[k].astype(np.float32), -1, (w, w), normalize=False,
                                   borderType=cv2.BORDER_CONSTANT)
    LOC = (LOC + np.roll(LOC, 1, 0) * 0.5 + np.roll(LOC, -1, 0) * 0.5) / 2.0      # smooth over levels a little
    # a peak must hold its own against the best surface NEARBY (+-4 cells), not only in its own window: an
    # alias of a top face's studs or edges just beside it is weaker than the face itself
    nb = 2 * int(cfg["sw_rival_cells"]) + 1
    rival = cv2.dilate(LOC.max(axis=0), np.ones((nb, nb), np.uint8))
    thr = np.maximum(cfg["sw_min_px"], cfg["sw_peak_frac"] * rival)
    up, dn = np.roll(LOC, -1, 0), np.roll(LOC, 1, 0)
    up[-1] = 0.0
    dn[0] = 0.0
    peak = (LOC >= thr[None]) & (LOC >= up) & (LOC >= dn) & (LOC > 0)
    # standing on the table: occupied in the band just above min_h (two views make phantom volume high up,
    # where each camera's ray lands on a DIFFERENT far object; near the table both rays land near the cell),
    # or a measured surface over the cell (a white brick on white paper: its sides are weak, its studs are not)
    band = np.arange(kmin, min(nh, kmin + int(round(cfg["stand_band_mm"] / hstep)) + 1))
    ks_seed = k2[:, 0, 0] <= int(cfg["seed_max_h"] / step2)
    has_surf = ((surf_cnt > 0) & peak & ks_seed[:, None, None]).any(axis=0)
    standing = (occ[band].mean(axis=0) >= cfg["stand_frac"]) | has_surf
    # hull top: the run of blocked levels from the table up (the first free level ends it), or the highest
    # surface in the cell
    free_from = np.where(~blocked[kmin:].all(axis=0), np.argmax(~blocked[kmin:], axis=0) + kmin, nh)
    surf_top = np.where(surf_cnt > 0, k2, -1).max(axis=0)
    U = np.where(standing, np.maximum(hs[np.maximum(free_from - 1, 0)] + hstep / 2.0,
                                      hs2[np.maximum(surf_top, 0)] + step2), 0.0)
    open_top = standing & (free_from >= nh)
    # blobs of standing cells (small specks dropped)
    n, lab = cv2.connectedComponents(standing.astype(np.uint8), connectivity=8)
    sizes = np.bincount(lab.ravel(), minlength=n)
    keep = sizes >= cfg["min_blob_cells"]
    keep[0] = False
    stand = keep[lab]
    h = np.zeros((fine.ny, fine.nx), np.float32)
    ts = time.perf_counter()
    Hloc = np.full((fine.ny, fine.nx), np.nan, np.float32)
    ok = peak & stand[None]
    anyok = ok.any(axis=0)
    ktop_s = np.where(ok, k2, -1).max(axis=0)                                 # the highest peak
    jj, ii = np.nonzero(anyok)
    kt = ktop_s[jj, ii]
    c0, cm, cp = LOC[kt, jj, ii], dn[kt, jj, ii], up[kt, jj, ii]
    den = cm - 2 * c0 + cp
    off = np.where(den < 0, np.clip(0.5 * (cm - cp) / np.where(den < 0, den, -1.0), -0.5, 0.5), 0.0)
    Hloc[jj, ii] = hs2[kt] + off * step2
    good = good_all
    t_sw = time.perf_counter() - ts
    found_top = ~np.isnan(Hloc)
    h[stand & found_top] = np.minimum(U, Hloc + cfg["top_pad_mm"])[stand & found_top]
    # cells of a blob with no texture of their own: the blob's highest measured top (else the hull / hmax)
    for b in np.nonzero(keep)[0]:
        m = lab == b
        rest = m & ~found_top
        if not rest.any():
            continue
        tops = Hloc[m & found_top]
        if len(tops):
            h[rest] = np.minimum(U[rest], float(tops.max()) + cfg["top_pad_mm"])
        else:
            h[rest] = np.where(open_top[rest], hmax, U[rest])
    blobs = []
    for b in np.nonzero(keep)[0]:
        m = lab == b
        info = {"label": int(b), "cells": int(m.sum()), "hull_top": float(U[m].max()),
                "open_top": bool(open_top[m].any()), "mask": m, "top": float(h[m].max())}
        tops = Hloc[m & found_top]
        info["sweep_top"] = float(tops.max()) if len(tops) else None
        if len(tops):
            kt = int(round(info["sweep_top"] / step2))
            mf = np.kron(m, np.ones((fine.f, fine.f), bool))
            sel = np.zeros_like(mf)
            for kq in (kt - 1, kt, kt + 1):
                if 0 <= kq < n2:
                    sel |= good[kq] & mf
            ys, xs = np.nonzero(sel)
            if len(xs) >= 10:
                info["top_pts"] = np.c_[fine.A_robot[0, 2] + fine.g * xs, fine.A_robot[1, 2] + fine.g * ys]
        blobs.append(info)
    h[h < cfg["min_h"]] = 0.0
    hm = HeightMap(x0=fine.x0c, y0=fine.y0c, cell=fine.cell, h=h.astype(np.float32), seen=seen, stamp=time.time())
    if debug is not None:
        debug.update({"cams": cams, "labels": labs, "g0": g0, "fine": fine, "occ": occ, "unj": unj, "hs": hs,
                      "hull_top": U, "judged_to": judged_to, "open_top": open_top, "blobs": blobs,
                      "robot_vox": robot_vox,
                      "t_cams_s": t1 - t0, "t_labels_s": t2 - t1, "t_carve_s": t3 - t2, "t_tops_s": t_sw,
                      "t_total_s": time.perf_counter() - t0})
    return hm


# ------------------------------------------------------------------ objects
def _found_height(d: dict, cube_mm: float) -> float:
    for k in ("height_mm", "h_mm"):
        if d.get(k) is not None:
            return float(d[k])
    if d.get("kind") in KIND_HEIGHT:
        return KIND_HEIGHT[d["kind"]]
    return float(d.get("size_mm", cube_mm) or cube_mm)


def _found_footprint(d: dict, cube_mm: float):
    if d.get("footprint_mm"):
        return float(d["footprint_mm"][0]), float(d["footprint_mm"][1])
    if d.get("kind") in KIND_FOOTPRINT:
        return KIND_FOOTPRINT[d["kind"]]
    s = float(d.get("size_mm", cube_mm) or cube_mm)
    return s, s


def obstacles_from_cubes(found: List[dict], cube_mm: float = 60.0, s2r=None) -> List[Obstacle]:
    """realcam.find output (its "cubes" list, or the dict holding it) -> Obstacles, robot frame.
    Each item may carry "footprint_mm": [l, w] and a brick kind ("yellow_2x4" 38.4 mm, "khaki_tall_2x4" 76.8 mm);
    otherwise it is a cube of size_mm (default cube_mm).  Position: robot "x", "y" if present (find with s2r),
    else sheet_x / sheet_y through s2r.  Yaw: "yaw_deg" (robot) if present, else the sheet yaw through s2r, else
    "angle".  Height: the piece's own (towers() raises it from the height map)."""
    if isinstance(found, dict):
        found = found.get("cubes", [])
    out = []
    for d in found or ():
        H = _found_height(d, cube_mm)
        fp = _found_footprint(d, cube_mm)
        if d.get("x") is not None:
            x, y = float(d["x"]), float(d["y"])
        elif s2r is not None and d.get("sheet_x") is not None:
            x, y = (float(v) for v in _sheet_xy_to_robot(s2r, d["sheet_x"], d["sheet_y"]))
        else:
            continue
        if d.get("yaw_deg") is not None:
            yaw = float(d["yaw_deg"])
        elif s2r is not None and d.get("sheet_yaw") is not None:
            yaw = s2r.yaw_to_robot(d["sheet_yaw"])
        else:
            yaw = float(d.get("angle", 0.0))
        top = H
        conf = float(d.get("confidence", 0.8))
        kind = "brick" if fp[0] != fp[1] else "cube"
        lab = f"{d.get('kind', '?')} {kind}"
        # h0 stays 0: a piece held up off the sheet is still treated as standing on it (conservative)
        out.append(Obstacle(kind=kind, x=x, y=y, size=fp, h0=0.0, h1=max(top, H),
                            yaw_deg=yaw, label=lab, source="find", confidence=conf))
    return out


def towers(heightmap: HeightMap, cubes: Sequence[Obstacle], levels: Optional[Sequence[float]] = None,
           search_mm: Optional[float] = None) -> List[Obstacle]:
    """Each found brick / cube: measure the height map over its footprint (70th percentile of the seen cells).
    Taller than the piece by more than
    half a short brick -> a TOWER whose height is the measured one and whose label gives the best-fitting stack of
    38.4 / 76.8 mm levels (60 mm for cubes).  Not taller -> the piece as found.  Lower (the map saw nothing there,
    e.g. hidden) -> kept as found (conservative)."""
    out = []
    search = CFG["tower_search_mm"] if search_mm is None else search_mm
    for o in cubes:
        lv = levels or ((60.0,) if o.kind == "cube" else (38.4, 76.8))
        Hm = _footprint_max(heightmap, o, search)
        if Hm is not None and Hm > o.h1 + 0.5 * min(lv):
            fit = stack_fit(Hm, lv)
            out.append(Obstacle(kind="tower", x=o.x, y=o.y, size=o.size, h0=o.h0, h1=float(Hm), yaw_deg=o.yaw_deg,
                                label=f"tower {Hm:.0f} mm (~{_stack_text(fit)} = {fit['total']:.0f})",
                                source=o.source + "+carve", confidence=o.confidence))
        else:
            out.append(o)
    return out


def _footprint_max(hm: HeightMap, o: Obstacle, grow: float) -> Optional[float]:
    a = math.radians(o.yaw_deg)
    c, s = math.cos(a), math.sin(a)
    ny, nx = hm.h.shape
    X, Y = np.meshgrid(hm.x0 + hm.cell * np.arange(nx), hm.y0 + hm.cell * np.arange(ny))
    lx = c * (X - o.x) + s * (Y - o.y)
    ly = -s * (X - o.x) + c * (Y - o.y)
    sx, sy = (o.size[0], o.size[1]) if o.shape == "box" else (o.size[0], o.size[0])
    inside = (np.abs(lx) <= sx / 2 + grow) & (np.abs(ly) <= sy / 2 + grow)
    sel = inside & hm.seen
    if sel.sum() < 3:
        return None
    # most of the footprint, not its highest cell: the cells round a piece carry the hull's over-reach
    return float(np.percentile(hm.h[sel], 70))


def _carve_objects(blobs, cfg) -> List[Obstacle]:
    """Blobs whose measured top face fits a brick (128 x 64) or a cube (60) -> Obstacles."""
    out = []
    bl, bw = cfg["brick_mm"]
    for b in blobs:
        if b.get("sweep_top") is None or "top_pts" not in b:
            continue
        pts = b["top_pts"].astype(np.float32)
        (cx, cy), (a_len, b_len), ang = cv2.minAreaRect(pts)     # a_len runs along `ang`
        g = 2.5
        a_len, b_len = a_len + g, b_len + g
        if a_len >= b_len:
            l, w = a_len, b_len
        else:
            l, w, ang = b_len, a_len, ang + 90.0
        H = float(b["top"])
        # the agreeing texture of a brick's top is mostly its studs (inset ~5 mm) and whatever edges survive
        if bl - 35.0 <= l <= bl + cfg["brick_tol_mm"] and abs(w - bw) <= cfg["brick_tol_mm"]:
            size, lv, kind = (bl, bw), (38.4, 76.8), "brick"
        elif abs(l - cfg["cube_mm"]) <= cfg["cube_tol_mm"] and abs(w - cfg["cube_mm"]) <= cfg["cube_tol_mm"]:
            size, lv, kind = (cfg["cube_mm"], cfg["cube_mm"]), (60.0,), "cube"
        else:
            continue
        fit = stack_fit(H, lv)
        nlev = sum(fit["n"].values())
        if nlev > 1:
            kind, lab = "tower", f"tower {H:.0f} mm (~{_stack_text(fit)} = {fit['total']:.0f})"
        else:
            lab = f"{kind} {H:.0f} mm"
        out.append(Obstacle(kind=kind, x=float(cx), y=float(cy), size=size, h0=0.0, h1=H, yaw_deg=float(ang) % 180.0,
                            label=lab, source="carve", confidence=0.7))
    return out


def retriangulate(found: List[dict], models: dict, s2r=None) -> List[dict]:
    """realcam.find assumes every piece stands on the sheet (top at size_mm).  When two cameras disagree on its
    place, the top is somewhere else: find the height at which both cameras' rays (through their own top-face
    estimates) meet, and the place there.  Adds "h_tri", "x_tri", "y_tri" (robot), "tri_gap_mm" to copies."""
    out = []
    for d in found or ():
        d = dict(d)
        pc = [p for p in d.get("per_cam", []) if p.get("cam") in models and p.get("sheet_x") is not None]
        if len(pc) >= 2:
            # q_c(h) = C + (P - C) (Cz + h) / (Cz + s): linear in h.  Least squares on q_A(h) - q_B(h) = 0.
            rows_a, rows_b, pts = [], [], []
            for p in pc[:2]:
                C = _cam_centre(models[p["cam"]])
                s = float(p.get("size_mm", d.get("size_mm", 60.0)))
                P = np.array([p["sheet_x"], p["sheet_y"], -s])
                k = (P - C)[:2] / (C[2] + s)
                base = C[:2] + (P - C)[:2] * C[2] / (C[2] + s)
                rows_a.append(k)
                rows_b.append(base)
            dk = rows_a[0] - rows_a[1]
            db = rows_b[0] - rows_b[1]
            hh = float(-(dk @ db) / max(dk @ dk, 1e-9))
            q = [rows_b[i] + rows_a[i] * hh for i in range(2)]
            m = (q[0] + q[1]) / 2
            d["h_tri"] = round(hh, 1)
            d["tri_gap_mm"] = round(float(np.linalg.norm(q[0] - q[1])), 1)
            d["sheet_x_tri"], d["sheet_y_tri"] = round(float(m[0]), 1), round(float(m[1]), 1)
            if s2r is not None:
                X, Y = _sheet_xy_to_robot(s2r, m[0], m[1])
                d["x_tri"], d["y_tri"] = round(float(X), 1), round(float(Y), 1)
        out.append(d)
    return out


def build_world(frames, models, s2r, robot_caps=None, found=None, static=(), cfg: Optional[dict] = None,
                robot_px_masks: Optional[dict] = None, debug: Optional[dict] = None) -> World:
    """One look: height map from the pole cameras + Obstacles for bricks / cubes / towers (from realcam.find's
    `found` if given, re-triangulated and measured against the map; plus brick- or cube-shaped blobs the map found
    by itself) + `static` (MODEL's poles, base, ...).  Notes say what could not be judged."""
    cfg = _cfg(cfg)
    t0 = time.perf_counter()
    dbg = {} if debug is None else debug
    hm = carve(frames, models, s2r, robot_caps, cell=cfg["cell"], hmax=cfg["hmax"], region=None, cfg=cfg,
               robot_px_masks=robot_px_masks, debug=dbg)
    obs: List[Obstacle] = list(static or ())
    notes = []
    if found:
        fl = found.get("cubes", []) if isinstance(found, dict) else list(found)
        fl = retriangulate(fl, models, s2r)
        for d in fl:
            if d.get("h_tri") is not None and abs(d["h_tri"] - d.get("size_mm", 60)) > 15:
                notes.append(f"{d.get('kind')} piece: the two cameras' estimates meet {d['h_tri']:.0f} mm above the "
                             f"sheet, not at its top ({d.get('size_mm', 60):.0f} mm): each camera fitted a different "
                             "part of it (top hidden by the tool, or tilted); its height comes from the map")
        fob = towers(hm, obstacles_from_cubes(fl, cfg["cube_mm"], s2r))
        obs += fob
    else:
        fob = []
    for o in _carve_objects(dbg.get("blobs", []), cfg):
        if all(math.hypot(o.x - f.x, o.y - f.y) > 50.0 for f in fob):
            obs.append(o)
    n_unseen = int((~hm.seen).sum())
    notes.append(f"{n_unseen} of {hm.seen.size} cells not judged from the table up to {cfg['seen_req_h']:.0f} mm "
                 "(off the plate, under or behind the arm, out of view)")
    if len(dbg.get("cams", {})) < 2:
        notes.append("fewer than two pole cameras: the table cannot be judged by two-view geometry")
    for b in dbg.get("blobs", []):
        if b.get("open_top") and b.get("sweep_top") is None:
            notes.append(f"something reaches the top of what the cameras can judge (cells {b['cells']}): "
                         f"assumed {cfg['hmax']:.0f} mm tall")
    dbg["t_world_s"] = time.perf_counter() - t0
    return World(obstacles=obs, heightmap=hm, stamp=time.time(), notes=notes)


# ------------------------------------------------------------------ overlay for a human
def _col_for_h(h, hmax=300.0):
    v = np.uint8(np.clip(h / hmax * 255, 0, 255))
    c = cv2.applyColorMap(np.array([[v]], np.uint8), cv2.COLORMAP_TURBO)[0, 0]
    return tuple(int(x) for x in c)


def draw_world(img, model, s2r, world: World, check: Optional[MoveCheck] = None) -> np.ndarray:
    """The world drawn into one camera's picture (full size): height-map cells as coloured tops (colour = height),
    unseen cells shaded grey at table level, obstacles as 3D boxes with labels, a move check's hits in red."""
    out = img.copy()
    H, W = out.shape[:2]
    sc = 1.0
    hm = world.heightmap
    over = out.copy()
    if hm is not None:
        ny, nx = hm.h.shape
        X, Y = np.meshgrid(hm.x0 + hm.cell * np.arange(nx), hm.y0 + hm.cell * np.arange(ny))
        c2 = hm.cell / 2
        quads = []
        for (iy, ix) in zip(*np.nonzero(~hm.seen)):
            quads.append((0.0, X[iy, ix], Y[iy, ix], (90, 90, 90)))
        order = np.argsort(hm.h[hm.h > 0])
        sel = list(zip(*np.nonzero(hm.h > 0)))
        for i in order:
            iy, ix = sel[i]
            quads.append((float(hm.h[iy, ix]), X[iy, ix], Y[iy, ix], _col_for_h(hm.h[iy, ix])))
        for hh, x, y, col in quads:
            P = []
            for dx, dy in ((-c2, -c2), (c2, -c2), (c2, c2), (-c2, c2)):
                sx, sy = _robot_xy_to_sheet(s2r, x + dx, y + dy)
                P.append([float(sx), float(sy), -hh])
            uv, z = _project(model, sc, np.array(P))
            if np.all(z > 1):
                cv2.fillConvexPoly(over, np.round(uv).astype(np.int32), col)
        out = cv2.addWeighted(over, 0.55, out, 0.45, 0)
        # outline of the map region
        ex = [(hm.x0 - c2, hm.y0 - c2), (hm.x0 + (nx - 0.5) * hm.cell, hm.y0 - c2),
              (hm.x0 + (nx - 0.5) * hm.cell, hm.y0 + (ny - 0.5) * hm.cell), (hm.x0 - c2, hm.y0 + (ny - 0.5) * hm.cell)]
        P = [[*map(float, _robot_xy_to_sheet(s2r, x, y)), 0.0] for x, y in ex]
        uv, z = _project(model, sc, np.array(P))
        cv2.polylines(out, [np.round(uv).astype(np.int32)], True, (255, 255, 255), 1, cv2.LINE_AA)
    edges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]
    for o in world.obstacles:
        P = _obstacle_corners_sheet(o, s2r)
        uv, z = _project(model, sc, P)
        if not np.all(z > 1):
            continue
        if np.any(np.abs(uv) > 5 * max(W, H)):
            continue
        col = {"find": (0, 255, 255), "carve": (255, 0, 255)}.get(o.source.split("+")[0], (255, 255, 0))
        for a, b in edges:
            cv2.line(out, tuple(int(v) for v in uv[a]), tuple(int(v) for v in uv[b]), col, 2, cv2.LINE_AA)
        txt = o.label or o.kind
        p = tuple(int(v) for v in uv[:4].mean(0))
        cv2.putText(out, txt, (p[0] - 60, p[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(out, txt, (p[0] - 60, p[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 1, cv2.LINE_AA)
    if check is not None:
        for hit in check.hits:
            sx, sy = _robot_xy_to_sheet(s2r, hit.at[0], hit.at[1])
            uv, z = _project(model, sc, np.array([[float(sx), float(sy), -hit.at[2]]]))
            if z[0] > 1:
                cv2.circle(out, tuple(int(v) for v in uv[0]), 12, (0, 0, 255), 3)
        y = 60
        for t in (check.problems + check.warnings)[:6]:
            cv2.putText(out, t[:110], (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2, cv2.LINE_AA)
            y += 24
    hdr = "height map: colour = height (blue low .. red 300 mm+), grey = not judged; boxes: yellow find, magenta carve"
    cv2.putText(out, hdr, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(out, hdr, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    return out


def draw_topdown(world: World, img, model, s2r, px_mm: float = 1.0) -> np.ndarray:
    """A top view (robot X to the right, robot Y down) of the map region: camera picture mapped onto the table,
    cells coloured by height with the number in mm, unseen cells hatched grey, obstacles outlined.  For a human
    checking the map against the picture."""
    hm = world.heightmap
    ny, nx = hm.h.shape
    W, H = int(nx * hm.cell * px_mm), int(ny * hm.cell * px_mm)
    X0, Y0 = hm.x0 - hm.cell / 2, hm.y0 - hm.cell / 2
    A = np.array([[1 / px_mm, 0, X0], [0, 1 / px_mm, Y0], [0, 0, 1.0]])                 # top-view px -> robot
    M = _plane_H(np.asarray(model["K"], float), model["R"], model["t"], 0.0) @ _M_robot_to_sheet(s2r) @ A
    base = cv2.warpPerspective(img, M, (W, H), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR)
    over = base.copy()
    c = hm.cell * px_mm
    for iy in range(ny):
        for ix in range(nx):
            x0, y0 = int(ix * c), int(iy * c)
            if not hm.seen[iy, ix]:
                cv2.line(over, (x0, y0 + int(c) - 1), (x0 + int(c) - 1, y0), (120, 120, 120), 1)
            elif hm.h[iy, ix] > 0:
                cv2.rectangle(over, (x0, y0), (x0 + int(c) - 1, y0 + int(c) - 1), _col_for_h(hm.h[iy, ix]), -1)
    out = cv2.addWeighted(over, 0.6, base, 0.4, 0)
    if c >= 9:
        for iy in range(ny):
            for ix in range(nx):
                if hm.seen[iy, ix] and hm.h[iy, ix] > 0:
                    cv2.putText(out, f"{hm.h[iy, ix]:.0f}", (int(ix * c) + 1, int(iy * c + c * 0.7)),
                                cv2.FONT_HERSHEY_PLAIN, 0.6 * c / 10, (0, 0, 0), 1)
    for o in world.obstacles:
        a = math.radians(o.yaw_deg)
        sx, sy = (o.size[0], o.size[1]) if o.shape == "box" else (o.size[0], o.size[0])
        pts = []
        for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            lx, ly = dx * sx / 2, dy * sy / 2
            X = o.x + math.cos(a) * lx - math.sin(a) * ly
            Y = o.y + math.sin(a) * lx + math.cos(a) * ly
            pts.append(((X - X0) * px_mm, (Y - Y0) * px_mm))
        col = {"find": (0, 255, 255), "carve": (255, 0, 255)}.get(o.source.split("+")[0], (255, 255, 0))
        cv2.polylines(out, [np.round(np.array(pts)).astype(np.int32)], True, col, 2)
        p = np.mean(pts, axis=0)
        cv2.putText(out, (o.label or o.kind)[:28], (int(p[0]) - 40, int(p[1])), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 0, 0), 3)
        cv2.putText(out, (o.label or o.kind)[:28], (int(p[0]) - 40, int(p[1])), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    col, 1)
    cv2.putText(out, "top view, robot X right / Y down; colour+number = height mm; hatched = not judged",
                (5, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return out
