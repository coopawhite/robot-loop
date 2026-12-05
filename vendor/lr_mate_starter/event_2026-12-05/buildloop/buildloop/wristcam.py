"""The wrist camera's view of one brick: how far the cup is off the brick's centre, how far its yaw is out, and
(after a place) whether the brick sits square and down on the one below.

The wrist camera model is realcam's (realcam/servo.py WristModel, realcam/wrist_auto.json): u = u_ref + J d,
u = pixel of the target in the wrist picture, d = target - cup in robot mm, one fit per hover height (the cup's
height above the sheet when the samples were taken).  So d = J^-1 (u - u_ref).  The camera turns with the
wrist: if the fit was learnt at R[15] = w0 and the look is at R[15] = w, robot offsets turn by
wrist_sign * (w - w0) (bricks.json "wrist_sign").

The brick's top face is found by colour (the buildloop colour table, camera "wrist" ranges if taught), the blob
nearest u_ref is taken, every contour point is mapped to robot mm with the model, and a rectangle is fitted
there (so the camera's tilt does not skew the angle).  The fitted size against the kind's L x W gives a scale:
a brick nearer the camera than when the model was learnt looks bigger, and the offset is divided by that scale.

Every answer is None when unsure (no blob, blob cut by the picture edge, not rectangular, wrong size);
WristCheck.last_reason says why.  Never moves anything.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .colour import load_table, ranges_for


def _rot(a_deg: float) -> np.ndarray:
    a = math.radians(a_deg)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def _wrap(a: float, p: float) -> float:
    return (float(a) + p / 2.0) % p - p / 2.0


class WristCheck:
    """WristCheck(fit=None, hover_h=None) -> .check(frame, ...) / .seat_check(frame, ...).

    fit: {"u_ref": [u, v], "J": [[..], [..]]} (a realcam wrist fit); None = realcam/wrist_auto.json's fit for
    hover_h (the nearest height learnt, flagged).  table: the colours_buildloop table (default bricks.json's).
    fit_wrist_deg: R[15] when the fit was learnt (default 0).  wrist_sign: bricks.json's (default +1)."""

    def __init__(self, fit: Optional[dict] = None, hover_h: Optional[float] = None, model_name: str = "wrist_auto.json",
                 table: Optional[dict] = None, fit_wrist_deg: float = 0.0, wrist_sign: Optional[float] = None,
                 min_area_px: float = 400.0, cam: str = "wrist"):
        self.notes: List[str] = []
        if fit is None:
            from realcam.servo import WristModel
            wm = WristModel(model_name)
            fits = wm.d.get("fits") or {}
            if hover_h is not None and wm._key(hover_h) in fits:
                fit = fits[wm._key(hover_h)]
            elif fits:
                k = min(fits, key=lambda k: abs(float(k) - float(hover_h or 0.0)))
                fit = fits[k]
                self.notes.append(f"wrist model learnt at hover {k} mm, used at {hover_h}: offsets less sure")
        self.fit = fit
        self.table = table or load_table()
        self.fit_wrist_deg = float(fit_wrist_deg)
        if wrist_sign is None:
            try:
                from realcam.find import bricks_cfg
                wrist_sign = float(bricks_cfg().get("wrist_sign", 1.0))
            except Exception:                         # noqa: BLE001
                wrist_sign = 1.0
        self.sign = float(wrist_sign)
        self.min_area = float(min_area_px)
        self.cam = cam
        self.last_reason = ""
        if fit is not None:
            self.u_ref = np.asarray(fit["u_ref"], float)
            self.J = np.asarray(fit["J"], float)
            self.Jinv = np.linalg.inv(self.J)

    # ------------------------------------------------------------------ helpers
    def _M(self, wrist_deg: float) -> np.ndarray:
        """px offset -> robot mm (2 x 2)."""
        return _rot(self.sign * (float(wrist_deg) - self.fit_wrist_deg)) @ self.Jinv

    def px_of(self, d_mm, wrist_deg: float = 0.0) -> np.ndarray:
        """Pixel of a point d (robot mm from the cup); for drawing test pictures."""
        return self.u_ref + self.J @ _rot(-self.sign * (float(wrist_deg) - self.fit_wrist_deg)) @ np.asarray(d_mm, float)

    def _mask(self, frame, colours: Sequence[str]) -> Optional[np.ndarray]:
        from realcam.find import brick_masks
        rs = ranges_for(self.table, self.cam)
        on = [c for c in colours if c in rs]
        if not on:
            return None
        ms = brick_masks(frame, rs, on)
        m = np.zeros(frame.shape[:2], np.uint8)
        for v in ms.values():
            m |= v
        return m

    def _blob(self, mask) -> Optional[np.ndarray]:
        """The contour nearest u_ref (containing it, else the closest), big enough."""
        cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cs = [c for c in cs if cv2.contourArea(c) >= self.min_area]
        if not cs:
            return None
        ref = (float(self.u_ref[0]), float(self.u_ref[1]))
        return max(cs, key=lambda c: cv2.pointPolygonTest(c, ref, True))

    def _to_mm(self, pts_px: np.ndarray, wrist_deg: float) -> np.ndarray:
        return (self._M(wrist_deg) @ (np.asarray(pts_px, float).reshape(-1, 2) - self.u_ref).T).T

    @staticmethod
    def _rect(pts_mm: np.ndarray):
        """(centre, (long, short), yaw deg of the long side in robot axes, 4 corners) of the min-area rectangle;
        the angle from the corners themselves (OpenCV's own angle convention changed between versions)."""
        r = cv2.minAreaRect(pts_mm.astype(np.float32))
        box = cv2.boxPoints(r).astype(float)
        e1, e2 = box[1] - box[0], box[2] - box[1]
        if np.hypot(*e1) < np.hypot(*e2):
            e1, e2 = e2, e1
        yaw = math.degrees(math.atan2(e1[1], e1[0]))
        return np.asarray(r[0], float), (float(np.hypot(*e1)), float(np.hypot(*e2))), _wrap(yaw, 180.0), box

    def _unsure(self, why: str):
        self.last_reason = why
        return None

    # ------------------------------------------------------------------ the brick under the cup
    def check(self, frame, colour: str, expect_yaw: Optional[float] = None, kind_cfg: Optional[dict] = None,
              wrist_deg: float = 0.0, min_rect: float = 0.85, scale_lim: Tuple[float, float] = (0.7, 1.45)) -> Optional[dict]:
        """At a hover over a brick: {"dx", "dy"} = brick centre - cup (robot mm; move the cup by this), "yaw"
        (robot deg of the brick's long side, mod 180), "yaw_err" (seen - expect_yaw, mod the kind's symmetry),
        "size_mm" [long, short] as the model sees them, "scale" (size / the kind's L x W; > 1 = nearer the camera
        than the model's height), "rect" (blob area / rectangle area), "conf" 0..1, "px" [u, v].  None if unsure."""
        self.last_reason = ""
        if self.fit is None:
            return self._unsure("no wrist camera model (realcam/wrist_auto.json has no fit)")
        if frame is None:
            return self._unsure("no wrist picture")
        m = self._mask(frame, [colour])
        if m is None:
            return self._unsure(f"colour {colour!r} is not in the colour table")
        c = self._blob(m)
        if c is None:
            return self._unsure(f"no {colour} blob in the wrist picture")
        h, w = m.shape[:2]
        x, y, bw, bh = cv2.boundingRect(c)
        if x <= 2 or y <= 2 or x + bw >= w - 3 or y + bh >= h - 3:
            return self._unsure("the brick runs off the edge of the wrist picture")
        area_px = float(cv2.contourArea(c))
        pts = self._to_mm(c.reshape(-1, 2), wrist_deg)
        centre, size, yaw, _ = self._rect(pts)
        poly_area = float(cv2.contourArea(pts.astype(np.float32)))
        rect = poly_area / max(1e-6, size[0] * size[1])
        if rect < min_rect:
            return self._unsure(f"the blob is not a clean rectangle ({rect:.2f}): covered or two bricks touching")
        scale = 1.0
        sym = 180.0
        if kind_cfg is not None:
            L, W = float(kind_cfg["L"]), float(kind_cfg["W"])
            sym = float(kind_cfg.get("sym_deg", 180.0))
            sl, sw = size[0] / max(L, W), size[1] / min(L, W)
            scale = math.sqrt(sl * sw)
            if not (scale_lim[0] <= scale <= scale_lim[1]) or abs(sl - sw) > 0.15 * scale:
                return self._unsure(f"size {size[0]:.0f} x {size[1]:.0f} mm does not look like a {L:.0f} x {W:.0f} "
                                    f"brick (scale {scale:.2f})")
            if abs(L - W) < 1.0:
                sym = 90.0
        M = cv2.moments(c)
        u = np.array([M["m10"] / M["m00"], M["m01"] / M["m00"]])
        d = centre / scale
        out = {"dx": round(float(d[0]), 2), "dy": round(float(d[1]), 2), "yaw": round(yaw, 2), "yaw_err": None,
               "size_mm": [round(size[0], 1), round(size[1], 1)], "scale": round(scale, 3), "rect": round(rect, 3),
               "area_px": round(area_px), "px": [round(float(u[0]), 1), round(float(u[1]), 1)],
               "conf": round(max(0.0, min(1.0, rect * (1.0 - abs(scale - 1.0)))), 3), "notes": list(self.notes)}
        if expect_yaw is not None:
            out["yaw_err"] = round(_wrap(yaw - float(expect_yaw), sym), 2)
        return out

    # ------------------------------------------------------------------ after a place
    def seat_check(self, frame, colour: str, below_colour: Optional[str] = None, kind_cfg: Optional[dict] = None,
                   ref_scale: Optional[float] = None, wrist_deg: float = 0.0, cam_dist_mm: Optional[float] = None,
                   yaw_tol: float = 2.0, peek_tol: float = 0.05, raise_tol: float = 0.03) -> Optional[dict]:
        """After placing a brick on another, from a hover over it: {"yaw_diff" (deg, the brick below's edges
        against the placed brick's, mod 90), "peek_frac" (share of the brick below showing past the placed
        one: 0 when square on top, as the lower brick is further away and looks smaller), "offset_mm"
        [dx, dy] (robot mm, placed - below; only when the colours differ), "scale" and "raised" (the placed
        brick looks bigger than ref_scale - the scale check() measured at the pick hover over a seated brick
        - so it is nearer the camera: sitting on its studs, not pushed down), "raised_mm" (with cam_dist_mm),
        "ok", "reasons"}.  None if unsure."""
        self.last_reason = ""
        if self.fit is None:
            return self._unsure("no wrist camera model")
        below_colour = below_colour or colour
        mt = self._mask(frame, [colour])
        mu = self._mask(frame, [colour, below_colour])
        if mt is None or mu is None:
            return self._unsure("colour not in the colour table")
        cu = self._blob(mu)
        if cu is None:
            return self._unsure("no brick blob in the wrist picture")
        pts_u = self._to_mm(cu.reshape(-1, 2), wrist_deg)
        area_u = float(cv2.contourArea(pts_u.astype(np.float32)))
        reasons: List[str] = []
        # the placed brick: its own colour blob if the colours differ, else the main edge direction of the union
        if below_colour != colour:
            ct = self._blob(mt)
            if ct is None:
                return self._unsure(f"no {colour} blob (the placed brick)")
            pts_t = self._to_mm(ct.reshape(-1, 2), wrist_deg)
            c_t, size_t, yaw_t, _ = self._rect(pts_t)
            area_t = float(cv2.contourArea(pts_t.astype(np.float32)))
        else:
            c_t, size_t, yaw_t, _ = self._rect(pts_u)
            area_t = None
        # edge directions of the union outline, mod 90 against the placed brick's
        eps = 1.0 * math.sqrt(abs(np.linalg.det(self.Jinv)))       # ~1 px in mm
        poly = cv2.approxPolyDP(pts_u.astype(np.float32).reshape(-1, 1, 2), max(0.2, eps), True).reshape(-1, 2)
        segs = []
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            ln = float(np.hypot(*(b - a)))
            if ln < 3.0:
                continue
            ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
            segs.append((ln, _wrap(ang - yaw_t, 90.0)))
        if below_colour == colour and segs:
            # same colour: the placed brick is the direction with the most edge length
            hist: Dict[int, float] = {}
            for ln, d in segs:
                hist[int(round(d))] = hist.get(int(round(d)), 0.0) + ln
            main = max(hist, key=lambda k: sum(v for kk, v in hist.items() if abs(_wrap(kk - k, 90.0)) <= 1.5))
            near = [(ln, d) for ln, d in segs if abs(_wrap(d - main, 90.0)) <= 1.5]
            shift = sum(ln * d for ln, d in near) / sum(ln for ln, _ in near)
            yaw_t = _wrap(yaw_t + shift, 180.0)
            segs = [(ln, _wrap(d - shift, 90.0)) for ln, d in segs]
        off = [(ln, d) for ln, d in segs if abs(d) > 1.5 and ln >= 6.0]
        yaw_diff = 0.0
        if off:
            # the brick below: the direction (other than the placed brick's) with the most edge length
            def mass(k):
                return sum(ln for ln, d in off if abs(d - k) <= 1.5)
            k = max((d for _, d in off), key=mass)
            if mass(k) >= 12.0:
                grp = [(ln, d) for ln, d in off if abs(d - k) <= 1.5]
                yaw_diff = sum(ln * d for ln, d in grp) / sum(ln for ln, _ in grp)
        # how much of the brick below shows past the placed brick
        if area_t is None:
            if kind_cfg is not None and ref_scale:
                area_t = float(kind_cfg["L"]) * float(kind_cfg["W"]) * float(ref_scale) ** 2
            else:
                area_t = min(area_u, size_t[0] * size_t[1])
        peek = max(0.0, area_u - area_t) / max(1e-6, area_t)
        out = {"yaw_diff": round(yaw_diff, 2), "peek_frac": round(peek, 3), "offset_mm": None,
               "yaw_placed": round(yaw_t, 2), "scale": None, "raised": None, "raised_mm": None}
        if below_colour != colour:
            # the brick below's visible part and the placed brick: their union's rectangle centre is halfway
            c_u, _, _, _ = self._rect(pts_u)
            if peek > peek_tol:
                out["offset_mm"] = [round(float(2 * (c_t - c_u)[0]), 1), round(float(2 * (c_t - c_u)[1]), 1)]
        if kind_cfg is not None:
            L, W = float(kind_cfg["L"]), float(kind_cfg["W"])
            if below_colour != colour or peek <= peek_tol:
                scale = math.sqrt((size_t[0] / max(L, W)) * (size_t[1] / min(L, W)))
                out["scale"] = round(scale, 3)
                if ref_scale:
                    out["raised"] = bool(scale / float(ref_scale) > 1.0 + raise_tol)
                    if cam_dist_mm:
                        out["raised_mm"] = round(float(cam_dist_mm) * (1.0 - float(ref_scale) / scale), 1)
        if abs(yaw_diff) > yaw_tol:
            reasons.append(f"turned {yaw_diff:+.1f} deg against the brick below")
        if peek > peek_tol:
            reasons.append(f"the brick below shows past it ({peek * 100:.0f} % of its top): off-centre or turned")
        if out["raised"]:
            reasons.append("looks nearer than a seated brick: sitting on its studs, push it down")
        out["ok"] = not reasons
        out["reasons"] = reasons
        return out
