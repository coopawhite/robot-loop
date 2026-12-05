"""Cube finder: HSV colour blobs -> fit a cube of known size resting on the sheet plane to each blob's
silhouette (projected 8-corner hull vs the blob, IoU) -> top-face centre and yaw in the sheet frame.
The top face lies on the plane z = -size (sheet frame, z down), so the answer IS the top-face centroid
back-projected onto plate + cube height, done with the whole silhouette instead of one pixel.
Then the pole cameras are fused (weighted by IoU and by how steeply each camera looks at the cube).
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional

import cv2
import numpy as np

from .geometry import box_corners, cube_corners, pixel_to_plane, project
from .sheet import SHEET_H, SHEET_W


def touch_limits() -> dict:
    """TOUCH's box and height window from config/hackathon_cell.json (controller_limits.touch); 2 Dec values
    if the file can't be read.  Keep these equal to the IF lines typed on the pendant."""
    import json, os
    d = {"x": [250.0, 850.0], "y": [-450.0, 450.0], "r13": [0.0, 150.0]}
    try:
        p = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "hackathon_cell.json")
        t = json.load(open(p))["controller_limits"]["touch"]
        d = {"x": [float(v) for v in t["box"]["x"]], "y": [float(v) for v in t["box"]["y"]],
             "r13": [float(t.get("r13_min_mm", 0.0)), float(t.get("r13_max_mm", 150.0))],
             "real_z_offset": float(t.get("real_z_offset_mm", 0.0))}
    except Exception:
        pass
    return d

# H 0..180, S 0..255, V 0..255 (OpenCV).  Red wraps round, so it has two ranges.
DEFAULT_COLOURS = {
    "red": [[0, 8, 110, 255, 60, 255], [168, 180, 110, 255, 60, 255]],
    "green": [[38, 95, 70, 255, 40, 255]],
    "blue": [[95, 130, 110, 255, 40, 255]],
    "orange": [[8, 25, 80, 255, 80, 255]],          # 5 Dec: the real orange/yellow 60 mm cube (H 13..17, S 100..128)
    "_min_area_px": 150,
    "_status": "defaults for a C920 under indoor light; tune with: python -m realcam tune",
}
COLOUR_ORDER = ["red", "green", "blue", "orange"]


def colour_masks(img, colours: Optional[dict] = None) -> Dict[str, np.ndarray]:
    colours = colours or DEFAULT_COLOURS
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    k3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    out = {}
    for name in COLOUR_ORDER:
        if name not in colours:
            continue
        m = np.zeros(hsv.shape[:2], np.uint8)
        for r in colours[name]:
            m |= cv2.inRange(hsv, np.array([r[0], r[2], r[4]], np.uint8), np.array([r[1], r[3], r[5]], np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k3)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k5)
        out[name] = m
    return out


def blobs(mask, min_area: float) -> List[np.ndarray]:
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return sorted([c for c in cs if cv2.contourArea(c) >= min_area], key=cv2.contourArea, reverse=True)


class _Fitter:
    """IoU between the projected cube silhouette and one blob, inside a padded box round the blob.
    dims = (L, W, H) fits a box (brick) instead of a cube of edge `size`; sym = the yaw period (90 for a square
    footprint, 180 for a rectangle)."""

    def __init__(self, contour, K, dist, R, t, size, img_shape, top_only=False, dims=None, sym=90.0, mode="iou"):
        x, y, w, h = cv2.boundingRect(contour)
        pad = int(max(w, h) * 0.6) + 10
        H, W = img_shape[:2]
        self.x0, self.y0 = max(0, x - pad), max(0, y - pad)
        x1, y1 = min(W, x + w + pad), min(H, y + h + pad)
        self.shape = (y1 - self.y0, x1 - self.x0)
        self.blob = np.zeros(self.shape, np.uint8)
        cv2.drawContours(self.blob, [contour - [self.x0, self.y0]], -1, 1, cv2.FILLED)
        self.area = float(self.blob.sum())
        self.K, self.dist, self.R, self.t, self.size = K, dist, R, t, size
        self.rv = cv2.Rodrigues(R)[0]
        self.buf = np.zeros(self.shape, np.uint8)
        self.cache = {}
        self.top_only = top_only           # dark sides (shadow) fail the colour test: fit the top face alone
        self.dims = None if dims is None else tuple(float(v) for v in dims)
        self.sym = float(sym)
        # mode "topin" (bricks): score = (share of the top face inside the blob) x (share of the blob inside the
        # whole box outline), so it does not matter which sides are lit enough to pass the colour test
        self.mode = mode
        if mode == "topin":
            self.buf2 = np.zeros(self.shape, np.uint8)

    def _poly(self, P, buf):
        p, _ = cv2.projectPoints(P, self.rv, self.t, self.K, self.dist)
        h = cv2.convexHull(p.reshape(-1, 2).astype(np.float32)) - np.array([self.x0, self.y0], np.float32)
        buf[:] = 0
        cv2.fillConvexPoly(buf, np.round(h * 4).astype(np.int32), 1, cv2.LINE_8, 2)

    def hull(self, x, y, yaw):
        P = cube_corners(x, y, yaw, self.size) if self.dims is None else box_corners(x, y, yaw, *self.dims)
        p, _ = cv2.projectPoints(P[:4] if self.top_only else P, self.rv, self.t, self.K, self.dist)
        return cv2.convexHull(p.reshape(-1, 2).astype(np.float32))

    def iou(self, x, y, yaw):
        key = (round(x, 2), round(y, 2), round(yaw % self.sym, 2))
        if key in self.cache:
            return self.cache[key]
        if self.mode == "topin":
            P = box_corners(x, y, yaw, *self.dims)
            self._poly(P[:4], self.buf)
            self._poly(P, self.buf2)
            nt = float(np.count_nonzero(self.buf))
            cov = float(np.count_nonzero(self.buf & self.blob)) / nt if nt > 0 else 0.0
            expl = float(np.count_nonzero(self.buf2 & self.blob)) / self.area if self.area > 0 else 0.0
            v = cov * expl
            self.cache[key] = v
            return v
        h = self.hull(x, y, yaw) - np.array([self.x0, self.y0], np.float32)
        self.buf[:] = 0
        cv2.fillConvexPoly(self.buf, np.round(h * 4).astype(np.int32), 1, cv2.LINE_8, 2)
        inter = float(np.count_nonzero(self.buf & self.blob))
        union = float(np.count_nonzero(self.buf)) + self.area - inter
        v = inter / union if union > 0 else 0.0
        self.cache[key] = v
        return v

    def fit(self, x0, y0, starts: int = 1):
        """Coarse grid round (x0, y0) over the yaw period, then a local refinement.  starts > 1 (bricks):
        refine the best coarse candidate of each of that many different yaws and keep the best result."""
        best = (-1.0, x0, y0, 0.0)
        side = self.size if self.dims is None else min(self.dims[0], self.dims[1])
        span, step = side * 0.5, max(2.0, side / 6.0)
        offs = np.arange(-span, span + 1e-6, step)
        per_yaw = []
        for yaw in range(0, int(round(self.sym)), 15):
            by = (-1.0, x0, y0, float(yaw))
            for dx in offs:
                for dy in offs:
                    v = self.iou(x0 + dx, y0 + dy, yaw)
                    if v > best[0]:
                        best = (v, x0 + dx, y0 + dy, float(yaw))
                    if v > by[0]:
                        by = (v, x0 + dx, y0 + dy, float(yaw))
            per_yaw.append(by)
        if starts <= 1:
            return self._refine(best, step)
        seeds = sorted(per_yaw, key=lambda b: -b[0])[:starts]
        return max((self._refine(b, step) for b in seeds), key=lambda r: r[0])

    def _refine(self, start, step):
        v, x, y, a = start
        for sxy, sa in ((step / 2, 5.0), (1.0, 2.0), (0.5, 1.0), (0.25, 0.5)):
            improved = True
            n = 0
            while improved and n < 60:
                improved, n = False, n + 1
                for ddx, ddy, dda in ((sxy, 0, 0), (-sxy, 0, 0), (0, sxy, 0), (0, -sxy, 0), (0, 0, sa), (0, 0, -sa),
                                      (sxy, sxy, 0), (-sxy, -sxy, 0), (sxy, -sxy, 0), (-sxy, sxy, 0)):
                    w = self.iou(x + ddx, y + ddy, a + dda)
                    if w > v + 1e-9:
                        v, x, y, a, improved = w, x + ddx, y + ddy, a + dda, True
        return v, x, y, a % self.sym


def find_in_camera(img, K, dist, R, t, sizes_by_colour: Dict[str, List[tuple]], colours: Optional[dict] = None,
                   roi_margin_mm: float = 250.0, min_iou: float = 0.45, cam: str = "?") -> List[dict]:
    """Candidates in one camera.  sizes_by_colour = {"red": [("original", 25.0), ("large", 60.0)], ...}:
    every size is tried and the best silhouette fit wins (so the cube set is identified too)."""
    colours = colours or DEFAULT_COLOURS
    min_area = float(colours.get("_min_area_px", DEFAULT_COLOURS["_min_area_px"]))
    K = np.asarray(K, float)
    dist = np.asarray(dist, float)
    C = -R.T @ t
    out = []
    for name, mask in colour_masks(img, colours).items():
        for c in blobs(mask, min_area):
            M = cv2.moments(c)
            if M["m00"] <= 0:
                continue
            uv = np.array([[M["m10"] / M["m00"], M["m01"] / M["m00"]]])
            bests = {False: None, True: None}
            for top_only, (set_name, size) in [(m, s) for m in (False, True) for s in sizes_by_colour.get(name, [])]:
                if top_only and bests[False] is not None and bests[False]["iou"] >= 0.85:
                    break                          # the whole cube fits well: no need to try the top face alone
                p = pixel_to_plane(uv, K, dist, R, t, -size / 2.0)[0]
                if not (-roi_margin_mm <= p[0] <= SHEET_W + roi_margin_mm and
                        -roi_margin_mm <= p[1] <= SHEET_H + roi_margin_mm):
                    continue
                if True:
                    f = _Fitter(c, K, dist, R, t, size, img.shape, top_only)
                    v, x, y, a = f.fit(float(p[0]), float(p[1]))
                    best = bests[top_only]
                    if best is None or v > best["iou"]:
                        top = np.array([x, y, -size])
                        ray = top - C
                        view = math.degrees(math.acos(abs(ray[2]) / np.linalg.norm(ray)))
                        best = {"cam": cam, "kind": name, "set": set_name, "size_mm": size, "sheet_x": x, "sheet_y": y,
                                "sheet_yaw": a, "iou": v, "view_deg_from_vertical": view, "fit": "top" if top_only else "cube",
                                "blob_px": float(M["m00"]), "hull": f.hull(x, y, a).reshape(-1, 2).tolist()}
                        bests[top_only] = best
            best, top = bests[False], bests[True]
            if top is not None and (best is None or top["iou"] > best["iou"] + 0.05):   # whole cube preferred
                best = top
            if best is not None and best["iou"] >= min_iou:
                out.append(best)
    return out


def _circ_mean90(angles, weights):
    z = sum(w * complex(math.cos(math.radians(4 * a)), math.sin(math.radians(4 * a))) for a, w in zip(angles, weights))
    return (math.degrees(math.atan2(z.imag, z.real)) / 4.0) % 90.0


def fuse(per_cam: List[dict], match_mm: float = 40.0, disagree_mm: float = 5.0) -> List[dict]:
    """Group the cameras' candidates by colour and position, weighted mean (IoU x cos(view angle))."""
    groups: List[List[dict]] = []
    for d in sorted(per_cam, key=lambda d: -d["iou"]):
        for g in groups:
            if (g[0]["kind"] == d["kind"] and all(x["cam"] != d["cam"] for x in g) and
                    math.hypot(g[0]["sheet_x"] - d["sheet_x"], g[0]["sheet_y"] - d["sheet_y"]) < match_mm):
                g.append(d)
                break
        else:
            groups.append([d])
    out = []
    for g in groups:
        w = [d["iou"] * max(0.05, math.cos(math.radians(d["view_deg_from_vertical"]))) for d in g]
        sw = sum(w)
        x = sum(wi * d["sheet_x"] for wi, d in zip(w, g)) / sw
        y = sum(wi * d["sheet_y"] for wi, d in zip(w, g)) / sw
        yaw = _circ_mean90([d["sheet_yaw"] for d in g], w)
        spread = max([math.hypot(a["sheet_x"] - b["sheet_x"], a["sheet_y"] - b["sheet_y"])
                      for i, a in enumerate(g) for b in g[i + 1:]] or [0.0])
        sizes = sorted({d["size_mm"] for d in g})
        best = max(g, key=lambda d: d["iou"])
        miou = sum(d["iou"] for d in g) / len(g)
        conf = miou * (1.0 if len(g) >= 2 and spread <= disagree_mm else 0.6 if len(g) >= 2 else 0.7)
        flags = []
        if len(g) >= 2 and spread > disagree_mm:
            flags.append(f"cameras disagree by {spread:.1f} mm")
        if len(sizes) > 1:
            flags.append(f"cameras disagree on the size {sizes}")
        if len(g) == 1:
            flags.append(f"seen by camera {g[0]['cam']} only")
        out.append({"kind": best["kind"], "set": best["set"], "size_mm": best["size_mm"],
                    "sheet_x": round(x, 2), "sheet_y": round(y, 2), "sheet_yaw": round(yaw, 1),
                    "confidence": round(conf, 3), "n_cams": len(g), "disagree_mm": round(spread, 2), "flags": flags,
                    "per_cam": [{k: (round(v, 2) if isinstance(v, float) else v) for k, v in d.items() if k != "hull"}
                                for d in g]})
    out.sort(key=lambda b: (COLOUR_ORDER.index(b["kind"]) if b["kind"] in COLOUR_ORDER else 9, b["sheet_x"]))
    return out


def sizes_for(cube_sets: Dict[str, Dict[str, float]], which: Optional[str] = None) -> Dict[str, List[tuple]]:
    names = [which] if which else list(cube_sets)
    out: Dict[str, List[tuple]] = {}
    for n in names:
        for colour, s in cube_sets[n].items():
            out.setdefault(colour, []).append((n, float(s)))
    return out


def find_cubes(frames: Dict[str, np.ndarray], cams: Dict[str, dict], cube_sets, which=None, colours=None,
               s2r=None, pr21_z=None, roi_margin_mm=40.0) -> dict:
    """frames {"A": img, "B": img}; cams {"A": {"K", "dist", "R", "t"}}.  s2r: a Sheet2Robot (optional).
    Returns {"cubes": [...], "per_cam": {...}, "warnings": [...]}."""
    sizes = sizes_for(cube_sets, which)
    per, allc, warn = {}, [], []
    for name, img in frames.items():
        if img is None or name not in cams:
            continue
        c = cams[name]
        got = find_in_camera(img, c["K"], c["dist"], c["R"], c["t"], sizes, colours, roi_margin_mm, cam=name)
        per[name] = got
        allc += got
    cubes = fuse(allc)
    for b in cubes:
        if s2r is not None:
            X, Y = s2r.to_robot(b["sheet_x"], b["sheet_y"])
            b["x"], b["y"] = round(X, 2), round(Y, 2)
            b["angle"] = round(((s2r.yaw_to_robot(b["sheet_yaw"]) + 45.0) % 90.0) - 45.0, 1)
            b["top_z"] = round(s2r.plate_z + b["size_mm"], 2)
            ref = pr21_z if pr21_z is not None else s2r.pr21_z
            b["height"] = None if ref is None else round(s2r.plate_z + b["size_mm"] - ref, 2)
            L = touch_limits()
            b["in_touch_box"] = bool(L["x"][0] <= X <= L["x"][1] and L["y"][0] <= Y <= L["y"][1] and
                                     (b["height"] is None or L["r13"][0] <= b["height"] <= L["r13"][1]))
            if not b["in_touch_box"]:
                b["flags"].append(f"outside the TOUCH box (X {L['x'][0]:.0f}..{L['x'][1]:.0f}, "
                                  f"Y {L['y'][0]:.0f}..{L['y'][1]:.0f}, R[13] {L['r13'][0]:.0f}..{L['r13'][1]:.0f})")
    if s2r is None:
        warn.append("no realcam/sheet2robot.json: sheet mm only (run: python -m realcam sheet2robot)")
    return {"cubes": cubes, "per_cam": per, "warnings": warn}


def annotate(img, per_cam_dets: List[dict], fused: Optional[List[dict]] = None):
    col = {"red": (0, 0, 255), "green": (0, 200, 0), "blue": (255, 80, 0)}
    for d in per_cam_dets:
        h = np.array(d["hull"], np.int32)
        cv2.polylines(img, [h], True, col.get(d["kind"], (255, 255, 255)), 2)
        x, y = h.min(axis=0)
        cv2.putText(img, f"{d['kind']} {d['size_mm']:.0f}mm iou {d['iou']:.2f}", (int(x), int(y) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 3)
        cv2.putText(img, f"{d['kind']} {d['size_mm']:.0f}mm iou {d['iou']:.2f}", (int(x), int(y) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, col.get(d["kind"], (0, 0, 0)), 1)
    if fused:
        yy = 30
        for b in fused:
            s = f"{b['kind']} {b['size_mm']:.0f}  sheet ({b['sheet_x']:.1f},{b['sheet_y']:.1f})"
            if "x" in b:
                s += f"  robot ({b['x']:.1f},{b['y']:.1f}) h {b['height']}  ang {b['angle']}"
            s += f"  conf {b['confidence']:.2f}"
            cv2.putText(img, s, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
            cv2.putText(img, s, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1)
            yy += 28
    return img


# ================================================================== bricks (5 Dec): boxes L x W x H, yaw mod 180
def bricks_cfg() -> dict:
    """realcam/bricks.json (REALCAM_DIR copy first, then the one shipped next to this file)."""
    import json, os
    from . import paths
    for p in (paths.cfg_path("bricks.json"), os.path.join(paths.PKG, "bricks.json")):
        if os.path.isfile(p):
            with open(p, encoding="utf-8") as f:
                return json.load(f)
    raise FileNotFoundError("realcam/bricks.json is missing")


def brick_masks(img, colours: Dict[str, list], on: List[str]) -> Dict[str, np.ndarray]:
    """Like colour_masks, for the brick colours in `on` (bricks.json colours)."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    k3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    out = {}
    for name in on:
        if name not in colours or name.startswith("_"):
            continue
        m = np.zeros(hsv.shape[:2], np.uint8)
        for r in colours[name]:
            m |= cv2.inRange(hsv, np.array([r[0], r[2], r[4]], np.uint8), np.array([r[1], r[3], r[5]], np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k3)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k5)
        out[name] = m
    return out


def brick_blobs(mask, min_area: float) -> List[np.ndarray]:
    """Like blobs(), but a blob inside a hole of another one counts too (a white brick on a dark mat lies inside
    a hole of the white sheet's blob)."""
    cs, hier = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hier is None:
        return []
    outer = [c for c, h in zip(cs, hier[0]) if h[3] < 0 and cv2.contourArea(c) >= min_area]
    return sorted(outer, key=cv2.contourArea, reverse=True)


def wrap_yaw(a: float, sym: float) -> float:
    """An angle in (-sym/2, sym/2]: the same brick pose for a footprint that repeats every sym degrees."""
    v = (float(a) + sym / 2.0) % sym - sym / 2.0
    return sym / 2.0 if abs(v + sym / 2.0) < 1e-9 else v


def find_bricks_in_camera(img, K, dist, R, t, kinds: Dict[str, dict], colours: Dict[str, list], on: List[str],
                          roi_margin_mm: float = 40.0, min_iou: float = 0.45, min_area: float = 400.0,
                          cam: str = "?") -> List[dict]:
    """One camera: every colour blob, fitted with every brick kind of that colour ("topin" score: the top face
    inside the blob, the blob inside the box outline, whichever sides pass the colour test).  Returns one entry per blob with all the
    kinds that fit ({"hyps": {kind: fit}}): the kind is decided across cameras (fuse_bricks), because a top face
    alone cannot tell a D2 (38.4 high) from a D7 lying flat (76.8 high) - the parallax between two cameras can."""
    K = np.asarray(K, float)
    dist = np.asarray(dist, float)
    C = -R.T @ t
    out = []
    for colour, mask in brick_masks(img, colours, on).items():
        for c in brick_blobs(mask, min_area):
            M = cv2.moments(c)
            if M["m00"] <= 0:
                continue
            uv = np.array([[M["m10"] / M["m00"], M["m01"] / M["m00"]]])
            hyps = {}
            for kname, k in kinds.items():
                if colour not in k.get("colours", []):
                    continue
                L, W, H, sym = float(k["L"]), float(k["W"]), float(k["H"]), float(k.get("sym_deg", 180.0))
                p = pixel_to_plane(uv, K, dist, R, t, -0.75 * H)[0]
                if not (-roi_margin_mm <= p[0] <= SHEET_W + roi_margin_mm and
                        -roi_margin_mm <= p[1] <= SHEET_H + roi_margin_mm):
                    continue
                f = _Fitter(c, K, dist, R, t, max(L, W), img.shape, False, dims=(L, W, H), sym=sym, mode="topin")
                v, x, y, a = f.fit(float(p[0]), float(p[1]), starts=4)
                if v < min_iou:
                    continue
                ray = np.array([x, y, -H]) - C
                view = math.degrees(math.acos(abs(ray[2]) / np.linalg.norm(ray)))
                hyps[kname] = {"cam": cam, "colour": colour, "kind": kname, "L": L, "W": W, "H": H,
                               "sym_deg": sym, "sheet_x": x, "sheet_y": y, "sheet_yaw": a, "iou": v,
                               "view_deg_from_vertical": view, "fit": "top+sides",
                               "blob_px": float(M["m00"]), "hull": f.hull(x, y, a).reshape(-1, 2).tolist()}
            if hyps:
                out.append({"cam": cam, "colour": colour, "blob_px": float(M["m00"]), "hyps": hyps})
    return out


def _circ_mean(angles, weights, period):
    f = 360.0 / period
    z = sum(w * complex(math.cos(math.radians(f * a)), math.sin(math.radians(f * a))) for a, w in zip(angles, weights))
    return (math.degrees(math.atan2(z.imag, z.real)) / f) % period


def fuse_bricks(per_cam: List[dict], match_mm: float = 30.0, disagree_mm: float = 6.0) -> List[dict]:
    """Group the cameras' blobs (same colour, a kind that puts them within match_mm), then choose the kind whose
    fits agree best: score = mean IoU - 0.03 per mm of disagreement over 3 mm (a wrong height shows up as tens of
    mm of disagreement between two cameras looking from different sides)."""
    groups: List[List[dict]] = []
    for d in sorted(per_cam, key=lambda d: -max(h["iou"] for h in d["hyps"].values())):
        for g in groups:
            if g[0]["colour"] != d["colour"] or any(x["cam"] == d["cam"] for x in g):
                continue
            near = any(k in g[0]["hyps"] and math.hypot(g[0]["hyps"][k]["sheet_x"] - h["sheet_x"],
                                                        g[0]["hyps"][k]["sheet_y"] - h["sheet_y"]) < match_mm
                       for k, h in d["hyps"].items())
            if near:
                g.append(d)
                break
        else:
            groups.append([d])
    out = []
    for g in groups:
        common = set(g[0]["hyps"])
        for d in g[1:]:
            common &= set(d["hyps"])
        if not common:                     # the cameras agree on no kind: keep the best single camera
            g = [g[0]]
            common = set(g[0]["hyps"])
        scored = []
        for k in common:
            fits = [d["hyps"][k] for d in g]
            spread = max([math.hypot(a["sheet_x"] - b["sheet_x"], a["sheet_y"] - b["sheet_y"])
                          for i, a in enumerate(fits) for b in fits[i + 1:]] or [0.0])
            miou = sum(f["iou"] for f in fits) / len(fits)
            scored.append((miou - 0.03 * max(0.0, spread - 3.0), k, fits, spread, miou))
        scored.sort(key=lambda s: -s[0])
        score, k, fits, spread, miou = scored[0]
        w = [f["iou"] * max(0.05, math.cos(math.radians(f["view_deg_from_vertical"]))) for f in fits]
        sw = sum(w)
        x = sum(wi * f["sheet_x"] for wi, f in zip(w, fits)) / sw
        y = sum(wi * f["sheet_y"] for wi, f in zip(w, fits)) / sw
        sym = fits[0]["sym_deg"]
        yaw = _circ_mean([f["sheet_yaw"] for f in fits], w, sym)
        conf = miou * (1.0 if len(fits) >= 2 and spread <= disagree_mm else 0.6 if len(fits) >= 2 else 0.7)
        flags = []
        if len(fits) >= 2 and spread > disagree_mm:
            flags.append(f"cameras disagree by {spread:.1f} mm")
        if len(fits) == 1:
            flags.append(f"seen by camera {fits[0]['cam']} only: the height (kind) is a guess from one view")
        if len(scored) > 1 and scored[1][0] > score - 0.05:
            flags.append(f"kind uncertain: {k} or {scored[1][1]}")
        out.append({"kind": k, "colour": fits[0]["colour"], "L": fits[0]["L"], "W": fits[0]["W"], "H": fits[0]["H"],
                    "sym_deg": sym, "sheet_x": round(x, 2), "sheet_y": round(y, 2), "sheet_yaw": round(yaw, 1),
                    "confidence": round(conf, 3), "n_cams": len(fits), "disagree_mm": round(spread, 2),
                    "kind_scores": {s[1]: round(s[0], 3) for s in scored}, "flags": flags,
                    "per_cam": [{kk: (round(v, 2) if isinstance(v, float) else v) for kk, v in f.items() if kk != "hull"}
                                for f in fits]})
    out.sort(key=lambda b: (b["colour"], b["kind"], b["sheet_x"]))
    return out


def find_bricks(frames: Dict[str, np.ndarray], cams: Dict[str, dict], cfg: Optional[dict] = None, s2r=None,
                pr21_z=None, colours_on: Optional[List[str]] = None, kinds: Optional[List[str]] = None,
                roi_margin_mm: float = 40.0) -> dict:
    """Bricks from the pole cameras.  cfg = bricks.json (default: realcam/bricks.json); colours_on / kinds
    override its "colours_on" / "find".  Each brick: kind, colour, L W H, sheet x y yaw, and with s2r the robot
    x, y, yaw (= angle, robot degrees, in (-sym/2, sym/2]), top_z (robot frame, like find_cubes), height above
    PR[21] and in_touch_box.  Returns {"bricks", "per_cam", "warnings", "kinds_tried", "colours_on"}."""
    cfg = cfg or bricks_cfg()
    on = list(colours_on or cfg.get("colours_on", ["tan"]))
    names = list(kinds or cfg.get("find", list(cfg["kinds"])))
    kd = {k: cfg["kinds"][k] for k in names if k in cfg["kinds"]}
    per, allc, warn = {}, [], []
    for name, img in frames.items():
        if img is None or name not in cams:
            continue
        c = cams[name]
        got = find_bricks_in_camera(img, c["K"], c["dist"], c["R"], c["t"], kd, cfg["colours"], on, roi_margin_mm,
                                    min_area=float(cfg.get("_min_area_px", 400)), cam=name)
        per[name] = got
        allc += got
    bricks = fuse_bricks(allc)
    count: Dict[str, int] = {}
    for b in bricks:
        key = f"{b['colour']}_{b['kind']}"
        count[key] = count.get(key, 0) + 1
        b["id"] = f"{key}_{count[key]}"
        if s2r is not None:
            X, Y = s2r.to_robot(b["sheet_x"], b["sheet_y"])
            b["x"], b["y"] = round(X, 2), round(Y, 2)
            b["yaw"] = round(wrap_yaw(s2r.yaw_to_robot(b["sheet_yaw"]), b["sym_deg"]), 1)
            b["angle"] = b["yaw"]
            b["plate_z"] = round(s2r.plate_z, 2)
            b["top_z"] = round(s2r.plate_z + b["H"], 2)
            ref = pr21_z if pr21_z is not None else s2r.pr21_z
            b["height"] = None if ref is None else round(s2r.plate_z + b["H"] - ref, 2)
            L = touch_limits()
            b["in_touch_box"] = bool(L["x"][0] <= X <= L["x"][1] and L["y"][0] <= Y <= L["y"][1] and
                                     (b["height"] is None or L["r13"][0] <= b["height"] <= L["r13"][1]))
            if not b["in_touch_box"]:
                b["flags"].append(f"outside the TOUCH box (X {L['x'][0]:.0f}..{L['x'][1]:.0f}, "
                                  f"Y {L['y'][0]:.0f}..{L['y'][1]:.0f}, R[13] {L['r13'][0]:.0f}..{L['r13'][1]:.0f})")
    if s2r is None:
        warn.append("no realcam/sheet2robot.json: sheet mm only (run: python -m realcam sheet2robot)")
    if "white" not in on:
        warn.append("white bricks are not looked for (white on the white sheet cannot be told apart by colour): "
                    "put white bricks on a dark mat and use --white")
    return {"bricks": bricks, "per_cam": per, "warnings": warn, "kinds_tried": list(kd), "colours_on": on}


def annotate_bricks(img, per_cam_blobs: List[dict], fused: Optional[List[dict]] = None):
    """Draw the best hypothesis of each blob (and the fused list as text)."""
    for d in per_cam_blobs:
        h = max(d["hyps"].values(), key=lambda f: f["iou"])
        if fused:                                             # draw the kind that won the fusion, if it is here
            won = [b["kind"] for b in fused if b["colour"] == d["colour"] and any(
                pc["cam"] == d["cam"] and abs(pc["sheet_x"] - d["hyps"].get(b["kind"], {}).get("sheet_x", 1e9)) < 0.1
                for pc in b["per_cam"])]
            if won and won[0] in d["hyps"]:
                h = d["hyps"][won[0]]
        if "hull" not in h:
            continue
        hp = np.array(h["hull"], np.int32)
        cv2.polylines(img, [hp], True, (0, 255, 255), 2)
        x, y = hp.min(axis=0)
        txt = f"{h['colour']} {h['kind']} iou {h['iou']:.2f} {h['fit']}"
        cv2.putText(img, txt, (int(x), int(y) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(img, txt, (int(x), int(y) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
    yy = 30
    for b in fused or []:
        s = f"{b['id']}  sheet ({b['sheet_x']:.1f},{b['sheet_y']:.1f}) yaw {b['sheet_yaw']:.0f}"
        if "x" in b:
            s += f"  robot ({b['x']:.1f},{b['y']:.1f}) yaw {b['yaw']} top h {b['height']}"
        s += f"  conf {b['confidence']:.2f}"
        cv2.putText(img, s, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(img, s, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1)
        yy += 28
    return img
