"""Synthetic camera images of the sheet and coloured cubes from known poses (no hardware; used by the tests
and by  python -m realcam selftest)."""
from __future__ import annotations

import math
from typing import List, Optional

import cv2
import numpy as np

from .geometry import box_corners, c920_estimate, cube_corners, project
from .sheet import SHEET_H, SHEET_W, render_sheet

BGR = {"red": (40, 35, 200), "green": (60, 170, 40), "blue": (190, 90, 25),
       "tan": (64, 113, 149),            # camera A, 5 Dec: tan brick top H17-18 S134-158 V138-160
       "white": (188, 229, 253),         # white brick top H19 S66 V253 (nearly the sheet's own colour)
       "mat": (38, 36, 34)}              # a dark mat under white bricks


def look_at(cam_pos, target):
    """R, t (X_cam = R X + t) for a camera at cam_pos looking at target, sheet frame (z down), level horizon."""
    C = np.asarray(cam_pos, float)
    z = np.asarray(target, float) - C
    z /= np.linalg.norm(z)
    down = np.array([0.0, 0.0, 1.0])
    y = down - np.dot(down, z) * z
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    R = np.vstack([x, y, z])
    return R, -R @ C


def pole_camera(corner: str = "A", height: float = 900.0, back: float = 300.0, side: float = 230.0):
    """A pole camera near one far corner of the sheet, looking at the sheet centre (about 67 deg down, as on the cart)."""
    cx, cy = SHEET_W / 2, SHEET_H / 2
    sx = -side if corner == "A" else side
    pos = (cx + sx, cy - back, -height)
    return look_at(pos, (cx, cy + 20.0, 0.0))


def tool_marker_corners(centre, yaw_deg: float = 0.0, size: float = 22.5) -> np.ndarray:
    """Sheet-frame corners (ArUco order TL, TR, BR, BL) of a flat marker facing UP (toward the pole cameras)."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    ex, ey = np.array([c, s, 0.0]), np.array([s, -c, 0.0])      # marker x, y; marker z = -sheet z (up)
    h = size / 2.0
    C = np.asarray(centre, float)
    return np.array([C - h * ex + h * ey, C + h * ex + h * ey, C + h * ex - h * ey, C - h * ex - h * ey])


def tool_markers(cup_xy, cup_height: float, above: float = 30.0, spacing: float = 70.0, yaw_deg: float = 0.0,
                 size: float = 22.5, ids=(48, 49), offset=(0.0, 0.0), dz: float = 0.0) -> List[dict]:
    """The two tool markers on a bar, spacing apart, `above` mm over the cup tip (centre of the pair).
    offset (a, b): the cup is NOT under the midpoint but at midpoint + a ex + b ey (ex = unit 48 -> 49 in sheet
    XY, ey = ex turned +90 deg), like the real bar (realcam/toolcal.py measures it).  dz: marker 48 sits dz mm
    higher than 49 (the bar tilts)."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    ex, ey = np.array([c, s]), np.array([-s, c])
    mid = np.asarray(cup_xy, float)[:2] - float(offset[0]) * ex - float(offset[1]) * ey
    z = -(float(cup_height) + float(above))
    out = []
    for sign, i in zip((-1.0, 1.0), ids):
        zi = z + (-dz / 2.0 if sign < 0 else dz / 2.0)
        out.append({"id": int(i), "centre": (mid[0] + sign * spacing / 2 * c, mid[1] + sign * spacing / 2 * s, zi),
                    "yaw": yaw_deg, "size": size})
    return out


def draw_tool_markers(img, R, t, K, markers: List[dict], dist=None) -> np.ndarray:
    """Paint ArUco DICT_4X4_50 markers (with a white quiet zone) at their 3D poses into a picture."""
    dist = np.zeros(5) if dist is None else dist
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    px = 240
    h, w = img.shape[:2]
    for m in markers:
        P = tool_marker_corners(m["centre"], m.get("yaw", 0.0), m.get("size", 22.5))
        Pw = tool_marker_corners(m["centre"], m.get("yaw", 0.0), m.get("size", 22.5) * 1.6)
        cv2.fillConvexPoly(img, np.round(project(Pw, K, dist, R, t) * 16).astype(np.int32), (235, 235, 235),
                           cv2.LINE_AA, 4)
        tex = cv2.cvtColor(cv2.aruco.generateImageMarker(d, int(m["id"]), px), cv2.COLOR_GRAY2BGR)
        src = np.float32([[0, 0], [px, 0], [px, px], [0, px]])
        dst = project(P, K, dist, R, t).astype(np.float32)
        H = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(tex, H, (w, h), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full((px, px), 255, np.uint8), H, (w, h), flags=cv2.INTER_NEAREST)
        img[mask > 0] = warped[mask > 0]
    return img


def render(R, t, cubes: List[dict], size=(1920, 1080), K=None, noise: float = 2.0, seed: int = 0,
           table=(120, 125, 128), side_shade: float = 1.0, tool: Optional[List[dict]] = None) -> np.ndarray:
    """cubes: [{"kind", "x", "y", "yaw", "size"}] in the sheet frame; tool: tool markers (tool_markers()).
    A box (brick) is {"kind": colour, "x", "y", "yaw", "dims": [L, W, H]} (no studs drawn)."""
    w, h = size
    K = np.array(c920_estimate(w, h)["K"]) if K is None else np.asarray(K, float)
    dist = np.zeros(5)
    img = np.full((h, w, 3), table, np.uint8)
    ppm = 4.0
    sheet = render_sheet(ppm)
    # homography sheet-texture pixels -> image: X = u/ppm, Y = v/ppm, z = 0
    Hs = K @ np.c_[R[:, 0], R[:, 1], t] @ np.diag([1 / ppm, 1 / ppm, 1.0])
    warped = cv2.warpPerspective(sheet, Hs, (w, h), flags=cv2.INTER_AREA)
    m = cv2.warpPerspective(np.full(sheet.shape[:2], 255, np.uint8), Hs, (w, h), flags=cv2.INTER_NEAREST)
    img[m > 0] = warped[m > 0]
    C = -R.T @ t
    faces = [(0, 1, 2, 3, "top", 1.0), (4, 5, 1, 0, "s", 0.7), (5, 6, 2, 1, "s", 0.6),
             (6, 7, 3, 2, "s", 0.75), (7, 4, 0, 3, "s", 0.55)]
    order = sorted(cubes, key=lambda c: -np.linalg.norm(np.array([c["x"], c["y"], 0.0]) - C))
    for c in order:
        if c.get("dims"):
            L, W, Hb = (float(v) for v in c["dims"])
            P = box_corners(c["x"], c["y"], c.get("yaw", 0.0), L, W, Hb)
            centre = np.array([c["x"], c["y"], -Hb / 2])
        else:
            P = cube_corners(c["x"], c["y"], c.get("yaw", 0.0), c["size"])
            centre = np.array([c["x"], c["y"], -c["size"] / 2])
        uv = project(P, K, dist, R, t)
        polys = []
        for f in faces:
            idx = f[:4]
            fc = P[list(idx)].mean(0)
            n = fc - centre
            if np.dot(n, C - fc) <= 0:       # back face
                continue
            col = tuple(int(v * f[5] * (side_shade if f[4] == "s" else 1.0)) for v in BGR[c["kind"]])
            polys.append((np.linalg.norm(fc - C), uv[list(idx)], col))
        for _, poly, col in sorted(polys, key=lambda p: -p[0]):
            cv2.fillConvexPoly(img, np.round(poly * 16).astype(np.int32), col, cv2.LINE_AA, 4)
    if tool:
        draw_tool_markers(img, R, t, K, tool)
    if noise > 0:
        rng = np.random.default_rng(seed)
        img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    img = cv2.GaussianBlur(img, (3, 3), 0.7)
    return img
