"""Camera geometry helpers (sheet frame, z down; see sheet.py)."""
from __future__ import annotations

import cv2
import numpy as np


def c920_estimate(w: int = 1920, h: int = 1080) -> dict:
    """Logitech C920 ESTIMATE: fx = fy = 1400 px at 1920 wide (scaled with the width), centre principal point,
    zero distortion."""
    f = 1400.0 * w / 1920.0
    return {"K": [[f, 0.0, w / 2.0], [0.0, f, h / 2.0], [0.0, 0.0, 1.0]], "dist": [0.0] * 5,
            "size": [int(w), int(h)], "source": "ESTIMATE"}


def scaled_K(intr: dict, w: int, h: int):
    """K and dist for an image of w x h (intrinsics scale with the image if it was saved at another size)."""
    K = np.array(intr["K"], float)
    sw, sh = intr.get("size", [w, h])
    if (sw, sh) != (w, h):
        K = K.copy()
        K[0] *= w / float(sw)
        K[1] *= h / float(sh)
        K[2] = [0, 0, 1]
    return K, np.asarray(intr.get("dist", [0.0] * 5), float)


def pose_Rt(pose: dict):
    R = np.array(pose["R"], float) if "R" in pose else cv2.Rodrigues(np.array(pose["rvec"], float))[0]
    return R, np.array(pose["tvec"], float).reshape(3)


def pixel_to_plane(uv, K, dist, R, t, z: float) -> np.ndarray:
    """Intersect the camera rays through pixels uv (N x 2) with the sheet-frame plane z (z = -h is h mm above
    the sheet).  Returns N x 3 points in the sheet frame."""
    uv = np.asarray(uv, float).reshape(-1, 1, 2)
    n = cv2.undistortPoints(uv, np.asarray(K, float), np.asarray(dist, float)).reshape(-1, 2)
    d = (R.T @ np.c_[n, np.ones(len(n))].T).T
    C = -R.T @ t
    s = (z - C[2]) / d[:, 2]
    return C[None, :] + s[:, None] * d


def project(pts, K, dist, R, t) -> np.ndarray:
    rv, _ = cv2.Rodrigues(np.asarray(R, float))
    p, _ = cv2.projectPoints(np.asarray(pts, float).reshape(-1, 3), rv, np.asarray(t, float),
                             np.asarray(K, float), np.asarray(dist, float))
    return p.reshape(-1, 2)


def cube_corners(x: float, y: float, yaw_deg: float, size: float) -> np.ndarray:
    """8 corners of a cube of edge size resting on the sheet (bottom z = 0, top z = -size), centre (x, y),
    yaw about the sheet z axis.  First 4 are the top face."""
    a = np.radians(yaw_deg)
    c, s = np.cos(a), np.sin(a)
    h = size / 2.0
    sq = np.array([[-h, -h], [h, -h], [h, h], [-h, h]])
    xy = sq @ np.array([[c, s], [-s, c]]) + [x, y]
    top = np.c_[xy, np.full(4, -size)]
    bot = np.c_[xy, np.zeros(4)]
    return np.vstack([top, bot])


def box_corners(x: float, y: float, yaw_deg: float, L: float, W: float, H: float) -> np.ndarray:
    """8 corners of an L x W x H box resting on the sheet (bottom z = 0, top z = -H), centre (x, y), length along
    the box's own x axis turned by yaw about the sheet z axis (same convention as cube_corners: box_corners with
    L = W = H = s gives the same 8 points).  First 4 are the top face."""
    a = np.radians(yaw_deg)
    c, s = np.cos(a), np.sin(a)
    hl, hw = L / 2.0, W / 2.0
    sq = np.array([[-hl, -hw], [hl, -hw], [hl, hw], [-hl, hw]])
    xy = sq @ np.array([[c, s], [-s, c]]) + [x, y]
    top = np.c_[xy, np.full(4, -H)]
    bot = np.c_[xy, np.zeros(4)]
    return np.vstack([top, bot])
