"""Camera closed-loop correction ("servo"): measure the CUP and the TARGET with the same cameras, move by the
difference, look again.  Calibration errors (sheet2robot touches, estimated intrinsics, flange offset) cancel
because both points come from the same pictures.

Cup:     tool markers 48 / 49 (ArUco DICT_4X4_50, realcam/tool.json size_mm, default 22.5) on the bar either side of
         the cup.  Each marker centre in the SHEET frame (mm, z down: z = -h is h mm above the sheet), best first:
           1. triangulated from two pole cameras;
           2. one camera + the marker's known height (tool.json marker_above_cup_each[id] or marker_above_cup_mm
              + the cup's height now);
           3. one camera, single-marker pose (cv2.solvePnP IPPE_SQUARE; 5..8 mm worse, last resort).
         Cup axis, both markers seen: midpoint of 48 and 49 + the calibrated tool.json "cup_offset"
         {"v": [a, b]}: cup = midpoint + a ex + b ey, ex = unit vector 48 -> 49 in sheet XY, ey = ex turned
         +90 deg (so the offset turns with the wrist).  python -m realcam.toolcal measures it (5 Dec real logs:
         the cup is ~8-12 mm from the midpoint).  No cup_offset: the midpoint (old behaviour).
         When both are seen, each marker's offset to that cup position is learned in its own frame (tool.json
         "axis_offset", tagged "to": "cup" or "midpoint"), so one marker alone still gives the axis afterwards;
         with a cup_offset, entries learned to the midpoint are not used and are re-learned from scratch.
Target:  the cube's sheet XY from find (pick) or the place spot's sheet XY (plan step "sheet_xy").
Answer:  correction (robot mm) = to_robot(target) - to_robot(cup).

Wrist fallback: every pick look with a pole answer also records where the target colour sits in the wrist picture
(u px) against d = cube - cup (robot mm); u = u_ref + J d is fitted by least squares (>= 3 samples at the same
hover height, realcam/wrist_auto.json).  When the pole cameras can't see the markers, the wrist answers
d = J^-1 (u - u_ref).  Wrist answers are logged but not learned from.

Learning: every look goes to runs/realcam/servo_corrections.jsonl.  refine() turns the first looks into a capped,
damped rigid update of sheet2robot.json (backup first): the cameras saw the cup at sheet C while the robot was at
P, so the true map should send C to P.

Fresh pictures (fix of 5 Dec 2026): each look uses only pictures taken strictly AFTER the arm arrived plus
settle_s (tool.json "settle_s", default 0.25 s).  run_prims passes the arrival time (time.monotonic() just after
the readback) as on_hover(..., arrived=t).  The cameras are read by background threads (realcam.cameras.
FreshCams), because grab(cap, flush=4) straight after a move handed back pictures from the Windows driver queue
that still showed the arm BEFORE the move, so the loop corrected the same error twice (12 -> 12 -> refused) or
oscillated.  A camera with no fresh picture within fresh_timeout_s (default 1.5 s) counts as not seen.

Never moves anything: realarm/runner.py run_prims owns the moves, checks and readbacks.
"""
from __future__ import annotations

import inspect
import json
import math
import os
import shutil
import time
from typing import Dict, List, Optional, Sequence

import cv2
import numpy as np

from . import paths
from .calib import Sheet2Robot
from .geometry import pixel_to_plane

TOOL_IDS = (48, 49)
SETTLE_S = 0.25           # pictures must be taken at least this long after the arm arrived
FRESH_TIMEOUT_S = 1.5     # wait this long for a fresh picture per look, then that camera counts as not seen
DEFAULTS = {"size_mm": 22.5, "marker_above_cup_mm": None, "axis_offset": {}, "settle_s": SETTLE_S,
            "fresh_timeout_s": FRESH_TIMEOUT_S}
# optional keys written by realcam/toolcal.py: "cup_offset" {"v": [a, b], "n", "rms_mm", ...},
# "marker_above_cup_each" {"48": mm, "49": mm}
_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
_PAR = cv2.aruco.DetectorParameters()
_PAR.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
_DET = cv2.aruco.ArucoDetector(_DICT, _PAR)


# ------------------------------------------------------------------ settings and logs
def tool_cfg() -> dict:
    return {**DEFAULTS, **(paths.load("tool.json") or {})}


def save_tool_cfg(c: dict) -> None:
    paths.save("tool.json", c)


def log_path() -> str:
    return os.path.join(paths.runs_dir(), "servo_corrections.jsonl")


def append_jsonl(path: str, rec: dict) -> None:
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(rec, default=_jd) + "\n")


def read_jsonl(path: str) -> List[dict]:
    if not os.path.isfile(path):
        return []
    out = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                try:
                    out.append(json.loads(line))
                except ValueError:
                    pass
    return out


def _jd(o):
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)


# ------------------------------------------------------------------ tool markers -> cup
def detect_tool(img) -> Dict[int, np.ndarray]:
    """{48: corners (4 x 2, ArUco order TL TR BR BL), 49: ...} for the tool markers in one picture."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    corners, ids, _ = _DET.detectMarkers(g)
    out = {}
    if ids is None:
        return out
    for c, i in zip(corners, ids.ravel()):
        if int(i) in TOOL_IDS:
            out[int(i)] = c.reshape(4, 2).astype(float)
    return out


def _undist(uv, K, dist):
    return cv2.undistortPoints(np.asarray(uv, float).reshape(-1, 1, 2), np.asarray(K, float),
                               np.asarray(dist, float)).reshape(-1, 2)


def _triangulate(obs: List[tuple]) -> np.ndarray:
    """obs: [(uv (N x 2), model)] for >= 2 cameras -> N x 3 sheet-frame points (linear least squares)."""
    n_pts = len(obs[0][0])
    out = []
    for k in range(n_pts):
        A = []
        for uv, m in obs:
            x, y = _undist([uv[k]], m["K"], m["dist"])[0]
            P = np.c_[m["R"], np.asarray(m["t"], float).reshape(3, 1)]
            A.append(x * P[2] - P[0])
            A.append(y * P[2] - P[1])
        _, _, Vt = np.linalg.svd(np.asarray(A))
        X = Vt[-1]
        out.append(X[:3] / X[3])
    return np.asarray(out)


def _pnp(corners, m, size) -> np.ndarray:
    h = size / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
    ok, rv, tv = cv2.solvePnP(obj, np.asarray(corners, float), np.asarray(m["K"], float), np.asarray(m["dist"], float),
                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        raise ValueError("solvePnP failed")
    Rm, _ = cv2.Rodrigues(rv)
    pts_cam = (Rm @ obj.T).T + tv.reshape(1, 3)
    R, t = np.asarray(m["R"], float), np.asarray(m["t"], float).reshape(3)
    return (R.T @ (pts_cam - t).T).T          # corners in the sheet frame


def marker_points(frames: Dict[str, np.ndarray], models: Dict[str, dict], cup_height_mm: Optional[float] = None,
                  tcfg: Optional[dict] = None) -> Dict[int, dict]:
    """Each visible tool marker: {"corners": 4 x 3 sheet-frame, "centre": 3, "method", "cams"}.
    cup_height_mm: the cup tip's height above the sheet now (needed for method 2)."""
    dets = {role: detect_tool(img) for role, img in frames.items() if role in models and img is not None}
    return marker_points_from_dets(dets, models, cup_height_mm, tcfg)


def marker_above(tcfg: dict, mid) -> Optional[float]:
    """Marker `mid`'s centre height above the cup tip (mm): its own calibrated value, else the common one."""
    each = tcfg.get("marker_above_cup_each") or {}
    v = each.get(str(mid))
    return float(v) if v is not None else (None if tcfg.get("marker_above_cup_mm") is None
                                           else float(tcfg["marker_above_cup_mm"]))


def marker_points_from_dets(dets: Dict[str, Dict[int, np.ndarray]], models: Dict[str, dict],
                            cup_height_mm: Optional[float] = None, tcfg: Optional[dict] = None) -> Dict[int, dict]:
    """marker_points() from detections already made: dets = {role: detect_tool(img)}."""
    tcfg = tcfg or tool_cfg()
    size = float(tcfg["size_mm"])
    seen: Dict[int, List[tuple]] = {}
    for role, d in dets.items():
        if role not in models or not d:
            continue
        for mid, c in d.items():
            seen.setdefault(int(mid), []).append((np.asarray(c, float), models[role], role))
    out = {}
    for mid, obs in seen.items():
        cams = [o[2] for o in obs]
        above = marker_above(tcfg, mid)
        try:
            if len(obs) >= 2:
                P = _triangulate([(o[0], o[1]) for o in obs])
                meth = "triangulated"
            elif above is not None and cup_height_mm is not None:
                c, m, _ = obs[0]
                z = -(float(cup_height_mm) + float(above))
                P = pixel_to_plane(c, m["K"], m["dist"], m["R"], np.asarray(m["t"], float).reshape(3), z)
                meth = "one camera + known height"
            else:
                c, m, _ = obs[0]
                P = _pnp(c, m, size)
                meth = "single-marker pose"
        except (ValueError, np.linalg.LinAlgError, cv2.error):
            continue
        out[mid] = {"corners": P, "centre": P.mean(0), "method": meth, "cams": cams}
    return out


def _frame2d(corners) -> tuple:
    """Marker's own 2D axes in the sheet XY plane (ex along TL->TR, ey perpendicular)."""
    c = np.asarray(corners, float)[:, :2]
    ex = (c[1] - c[0]) + (c[2] - c[3])
    ex /= np.linalg.norm(ex) + 1e-12
    ey = np.array([-ex[1], ex[0]])
    return ex, ey


def pair_frame(c48, c49) -> tuple:
    """The marker pair's 2D axes in sheet XY: ex = unit vector 48 -> 49, ey = ex turned +90 deg."""
    ex = np.asarray(c49, float)[:2] - np.asarray(c48, float)[:2]
    ex = ex / (np.linalg.norm(ex) + 1e-12)
    return ex, np.array([-ex[1], ex[0]])


def cup_offset(tcfg: dict) -> Optional[List[float]]:
    """The calibrated [a, b] (tool.json cup_offset.v), or None if not calibrated."""
    co = tcfg.get("cup_offset")
    if isinstance(co, dict) and co.get("v") is not None:
        return [float(co["v"][0]), float(co["v"][1])]
    return None


def cup_xy_both(mk: Dict[int, dict], tcfg: dict) -> tuple:
    """(cup sheet XY, midpoint sheet XY, calibrated?) from markers 48 and 49 (both must be in mk)."""
    mid = (mk[48]["centre"][:2] + mk[49]["centre"][:2]) / 2.0
    v = cup_offset(tcfg)
    if v is None:
        return mid, mid, False
    ex, ey = pair_frame(mk[48]["centre"], mk[49]["centre"])
    return mid + v[0] * ex + v[1] * ey, mid, True


def learn_axis_offset(offs: dict, i: int, corners, centre, cup_xy, to: str, n_cap: int = 50) -> dict:
    """Running mean of marker i's offset to the cup, in the marker's own frame; restarts if the reference
    changed (an entry learned to the midpoint is thrown away once a cup_offset is calibrated)."""
    ex, ey = _frame2d(corners)
    d = np.asarray(cup_xy, float)[:2] - np.asarray(centre, float)[:2]
    new = [float(d @ ex), float(d @ ey)]
    old = offs.get(str(i))
    if old and old.get("to", "midpoint") != to:
        old = None
    n = int(old["n"]) if old else 0
    if old:
        new = [(old["v"][k] * n + new[k]) / (n + 1) for k in range(2)]
    offs[str(i)] = {"v": [round(v, 3) for v in new], "n": min(n + 1, n_cap), "to": to}
    return offs[str(i)]


def cup_from_markers(mk: Dict[int, dict], tcfg: Optional[dict] = None, learn: bool = True) -> Optional[dict]:
    """Cup axis sheet XY from the tool markers (calibrated cup_offset if present, else the midpoint); learns each
    marker's offset to that cup position when both are seen."""
    tcfg = tcfg if tcfg is not None else tool_cfg()
    offs = tcfg.setdefault("axis_offset", {})
    to = "cup" if cup_offset(tcfg) is not None else "midpoint"
    if all(i in mk for i in TOOL_IDS):
        cup, mid, cal = cup_xy_both(mk, tcfg)
        if learn:
            for i in TOOL_IDS:
                learn_axis_offset(offs, i, mk[i]["corners"], mk[i]["centre"], cup, to)
        return {"xy": cup, "midpoint": mid, "how": "both markers + cup offset" if cal else "both markers",
                "methods": sorted({mk[i]["method"] for i in TOOL_IDS}),
                "cams": sorted({c for i in TOOL_IDS for c in mk[i]["cams"]})}
    for i in TOOL_IDS:
        e = offs.get(str(i))
        if i in mk and e and e.get("to", "midpoint") == to:
            ex, ey = _frame2d(mk[i]["corners"])
            v = e["v"]
            return {"xy": mk[i]["centre"][:2] + v[0] * ex + v[1] * ey, "how": f"marker {i} + learned offset",
                    "methods": [mk[i]["method"]], "cams": mk[i]["cams"]}
    return None


def correction(target_sheet_xy: Sequence[float], cup_sheet_xy: Sequence[float], s2r: Sheet2Robot) -> List[float]:
    tx, ty = s2r.to_robot(*target_sheet_xy)
    cx, cy = s2r.to_robot(*cup_sheet_xy)
    return [tx - cx, ty - cy]


# ------------------------------------------------------------------ wrist camera, taught by the pole cameras
def colour_pixel(img, colour: str, colours: Optional[dict] = None) -> Optional[List[float]]:
    """Centroid (px) of the biggest blob of a colour in the wrist picture (None if nothing big enough)."""
    from .find import DEFAULT_COLOURS, colour_masks
    colours = colours or paths.load("colours.json") or DEFAULT_COLOURS
    m = colour_masks(img, colours).get(colour)
    if m is None:
        return None
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cs = [c for c in cs if cv2.contourArea(c) >= 400]
    if not cs:
        return None
    M = cv2.moments(max(cs, key=cv2.contourArea))
    return [M["m10"] / M["m00"], M["m01"] / M["m00"]]


class WristModel:
    """u = u_ref + J d  (u: target pixel in the wrist picture; d = cube - cup, robot mm), one fit per hover height."""

    def __init__(self, name: str = "wrist_auto.json"):
        self.name = name
        self.d = paths.load(name) or {"samples": [], "fits": {}}

    @staticmethod
    def _key(h):
        return str(int(round(float(h) / 5.0) * 5))

    def add(self, u, d, h, colour="") -> Optional[dict]:
        self.d["samples"].append({"u": [float(v) for v in u], "d": [float(v) for v in d], "h": float(h),
                                  "colour": colour, "t": time.time()})
        self.d["samples"] = self.d["samples"][-200:]
        fit = self.fit(h)
        paths.save(self.name, self.d)
        return fit

    def fit(self, h) -> Optional[dict]:
        k = self._key(h)
        S = [s for s in self.d["samples"] if self._key(s["h"]) == k]
        if len(S) < 3:
            return None
        A, b = [], []
        for s in S:
            dx, dy = s["d"]
            A.append([1, 0, dx, dy, 0, 0])
            A.append([0, 1, 0, 0, dx, dy])
            b += s["u"]
        A, b = np.asarray(A, float), np.asarray(b, float)
        if np.linalg.matrix_rank(A) < 6:
            return None
        p, *_ = np.linalg.lstsq(A, b, rcond=None)
        res = float(np.sqrt(np.mean((A @ p - b) ** 2)))
        J = [[p[2], p[3]], [p[4], p[5]]]
        if abs(np.linalg.det(J)) < 1e-6:
            return None
        f = {"u_ref": [float(p[0]), float(p[1])], "J": [[float(v) for v in r] for r in J], "n": len(S),
             "rms_px": round(res, 2), "h": float(k)}
        self.d["fits"][k] = f
        return f

    def offset(self, u, h) -> Optional[List[float]]:
        f = self.d["fits"].get(self._key(h))
        if not f:
            return None
        d = np.linalg.solve(np.asarray(f["J"], float), np.subtract(u, f["u_ref"]))
        return [float(d[0]), float(d[1])]


# ------------------------------------------------------------------ the eyes used by run_prims' on_hover hook
class HoverServo:
    """on_hover(row, link, it, pose) -> {"corr": [dx, dy] robot mm, ...} or None (could not measure).

    targets: {plan step index: (sheet_x, sheet_y)}; colours per step for the wrist ({step: "green"}).
    grabber(): {"A": img, "B": img, "wrist": img} pictures (tests, practice); called as grabber(after=t) when it
        takes an `after` argument (pictures must be taken at or after monotonic time t), else grabber().
    open_fn(role): a capture for "A" / "B" / "wrist" or None (default: realcam.cameras.open_role for the roles in
        cams.json).  The default camera path reads them with FreshCams: only pictures taken after arrival +
        settle_s are used.
    models_fn(frames): camera models (default realcam.cameras.cam_models with relocate=True).
    z_sheet: kit-frame Z of the sheet surface (cup-tip frame), to know the cup's height now.
    settle_s / fresh_timeout_s: default tool.json "settle_s" (0.25) / "fresh_timeout_s" (1.5)."""

    def __init__(self, targets: Dict[int, Sequence[float]], s2r: Optional[Sheet2Robot] = None, grabber=None,
                 models_fn=None, z_sheet: Optional[float] = None, colours: Optional[Dict[int, str]] = None,
                 wrist: Optional[WristModel] = None, log_file: Optional[str] = None, learn: bool = True,
                 open_fn=None, settle_s: Optional[float] = None, fresh_timeout_s: Optional[float] = None):
        self.targets = {int(k): tuple(map(float, v)) for k, v in targets.items() if v is not None}
        if s2r is None:
            d = paths.load("sheet2robot.json")
            s2r = Sheet2Robot(d) if d else None          # no map yet: every look answers None (logged)
        self.s2r = s2r
        self.grabber = grabber
        self.models_fn = models_fn
        self.z_sheet = z_sheet
        self.colours = colours or {}
        self.wrist = wrist if wrist is not None else WristModel()
        self.log_file = log_file or log_path()
        self.learn = learn
        self.tcfg = tool_cfg()
        self.settle_s = float(settle_s if settle_s is not None else self.tcfg.get("settle_s", SETTLE_S))
        self.fresh_timeout_s = float(fresh_timeout_s if fresh_timeout_s is not None
                                     else self.tcfg.get("fresh_timeout_s", FRESH_TIMEOUT_S))
        self.open_fn = open_fn
        self.caps = {}
        self.cams = None                    # realcam.cameras.FreshCams over self.caps, made at the first look
        self.last_fresh = {}                # per camera: was the last look's picture fresh, and how late
        self._grab_after = _takes(grabber, "after") if grabber is not None else False
        self.session = time.strftime("%Y%m%d_%H%M%S")

    # cameras
    def _open(self, role):
        if self.open_fn is not None:
            return self.open_fn(role)
        from .cameras import cams_cfg, open_role
        cfg = cams_cfg()
        if role not in cfg:
            return None
        return open_role(role, cfg)[0]

    def _frames(self, after: Optional[float] = None):
        """Pictures taken at or after monotonic time `after` (None: from now on)."""
        if self.grabber is not None:
            return self.grabber(after=after) if self._grab_after else self.grabber()
        if self.cams is None:
            from .cameras import FreshCams
            for r in ("A", "B", "wrist"):
                try:
                    self.caps[r] = self._open(r)
                except SystemExit:
                    self.caps[r] = None
            self.cams = FreshCams(self.caps)
        frames, self.last_fresh = self.cams.fresh_frames(after, self.fresh_timeout_s)
        return frames

    def _models(self, frames):
        if self.models_fn is not None:
            return self.models_fn(frames)
        from .cameras import cam_models
        return cam_models({r: f for r, f in frames.items() if r in ("A", "B") and f is not None}, relocate=True)

    def close(self):
        if self.cams is not None:
            self.cams.close()               # stops the reader threads, then releases
            self.cams = None
        else:
            for c in self.caps.values():
                try:
                    if c is not None:
                        c.release()
                except Exception:
                    pass
        self.caps = {}

    def __call__(self, row, link, it=0, pose=None, arrived=None):
        return self.on_hover(row, link, it, pose, arrived=arrived)

    def on_hover(self, row, link, it=0, pose=None, arrived: Optional[float] = None) -> Optional[dict]:
        """arrived: time.monotonic() when the arm was confirmed at `pose` (the readback); None = now."""
        n = int(row.get("step", -1))
        if n not in self.targets:
            return None
        pose = list(pose if pose is not None else row["pose"])
        z_sheet = self.z_sheet if self.z_sheet is not None else float(getattr(link, "z_ref", 0.0))
        cup_h = float(pose[2]) - z_sheet
        t_call = time.monotonic()
        arrived = t_call if arrived is None else float(arrived)
        self.last_fresh = {}
        frames = self._frames(after=arrived + self.settle_s)
        rec = {"t": time.time(), "session": self.session, "step": n, "it": int(it), "part": row.get("part", ""),
               "label": row.get("label", ""), "commanded_robot_xyz": [round(float(v), 2) for v in pose[:3]],
               "target_sheet_xy": list(self.targets[n]), "cup_height_mm": round(cup_h, 1),
               "called_after_arrival_s": round(t_call - arrived, 3), "settle_s": self.settle_s,
               "look_s": round(time.monotonic() - t_call, 3)}
        if self.last_fresh:
            rec["frames"] = {r: dict(v, after_arrival_s=round(v["after_s"] + self.settle_s, 3)) if v.get("fresh")
                             else v for r, v in self.last_fresh.items()}
        res = None
        if self.s2r is None:
            rec.update(source=None, error="no sheet2robot.json (python -m realcam touch / calib first)")
            append_jsonl(self.log_file, rec)
            return None
        try:
            models = self._models(frames)
            mk = marker_points({r: frames.get(r) for r in ("A", "B")}, models, cup_h, self.tcfg)
            cup = cup_from_markers(mk, self.tcfg, learn=self.learn)
        except Exception as e:                     # noqa: BLE001 -- a camera problem means "no answer", never a crash
            rec["error"] = f"pole cameras: {e}"
            mk, cup = {}, None
        rec["markers"] = {str(k): {"centre": [round(float(v), 2) for v in m["centre"]], "method": m["method"],
                                   "cams": m["cams"]} for k, m in mk.items()}
        if cup is not None:
            corr = correction(self.targets[n], cup["xy"], self.s2r)
            res = {"corr": corr, "source": "pole", "how": cup["how"], "cams": cup["cams"]}
            rec.update(cup_sheet_xy=[round(float(v), 2) for v in cup["xy"]], source="pole", how=cup["how"],
                       methods=cup["methods"])
            if cup.get("midpoint") is not None:
                rec["midpoint_sheet_xy"] = [round(float(v), 2) for v in cup["midpoint"]]
            if self.learn:
                save_tool_cfg(self.tcfg)
            colour = self.colours.get(n)
            if (colour and "wrist" in frames and frames["wrist"] is not None and str(row.get("label", "")).startswith("pick")):
                u = colour_pixel(frames["wrist"], colour)
                if u is not None:
                    fit = self.wrist.add(u, corr, cup_h, colour)
                    rec["wrist_sample"] = {"u": [round(v, 1) for v in u], "fit_n": None if fit is None else fit["n"]}
        else:
            colour = self.colours.get(n)
            if colour and frames.get("wrist") is not None and str(row.get("label", "")).startswith("pick"):
                u = colour_pixel(frames["wrist"], colour)
                d = None if u is None else self.wrist.offset(u, cup_h)
                if d is not None:
                    res = {"corr": d, "source": "wrist", "how": "wrist model", "cams": ["wrist"]}
                    rec.update(source="wrist", wrist_u=[round(v, 1) for v in u])
        if res is not None:
            rec["corr_robot_xy"] = [round(float(v), 3) for v in res["corr"]]
            rec["err_mm"] = round(float(math.hypot(*res["corr"])), 3)
        else:
            rec["source"] = None
        append_jsonl(self.log_file, rec)
        return res


def _takes(fn, name: str) -> bool:
    """True if fn can be called with keyword `name` (named parameter or **kwargs)."""
    try:
        ps = inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False
    return name in ps or any(p.kind == inspect.Parameter.VAR_KEYWORD for p in ps.values())


# ------------------------------------------------------------------ learning: refine sheet2robot.json
def refine(log_file: Optional[str] = None, s2r_name: str = "sheet2robot.json", cap_mm: float = 3.0,
           cap_deg: float = 0.5, damping: float = 0.5, min_samples: int = 3, since: Optional[float] = None,
           write: bool = True) -> dict:
    """Capped, damped rigid update of sheet2robot from the first pole looks (it == 0): the cameras saw the cup at
    sheet C while the robot held it at P, so the map should send C to P.  Writes a backup first."""
    recs = [r for r in read_jsonl(log_file or log_path())
            if r.get("source") == "pole" and int(r.get("it", 0)) == 0 and r.get("cup_sheet_xy")
            and (since is None or r.get("t", 0) >= since)]
    d = paths.load(s2r_name)
    if d is None:
        return {"ok": False, "reason": f"no {s2r_name}"}
    if len(recs) < min_samples:
        return {"ok": False, "reason": f"{len(recs)} pole looks (need {min_samples})", "n": len(recs)}
    old = Sheet2Robot(d)
    C = np.array([r["cup_sheet_xy"] for r in recs], float)
    P = np.array([r["commanded_robot_xyz"][:2] for r in recs], float)
    S = np.c_[C[:, 0], -C[:, 1]]
    sc, pc = S.mean(0), P.mean(0)
    spread = float(np.sqrt(((S - sc) ** 2).sum(1).mean()))
    if spread > 30.0 and len(recs) >= 3:
        H = (S - sc).T @ (P - pc)
        U, _, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1] *= -1
            R = Vt.T @ U.T
        phi_fit = math.atan2(R[1, 0], R[0, 0])
    else:
        phi_fit = old.phi                     # too little spread: translation only
    dphi = math.atan2(math.sin(phi_fit - old.phi), math.cos(phi_fit - old.phi))
    dphi = max(-math.radians(cap_deg), min(math.radians(cap_deg), damping * dphi))
    phi_new = old.phi + dphi
    c_sheet = C.mean(0)
    now = np.array(old.to_robot(*c_sheet))
    Rn = np.array([[math.cos(phi_new), -math.sin(phi_new)], [math.sin(phi_new), math.cos(phi_new)]])
    resid = P - (np.c_[C[:, 0], -C[:, 1]] @ Rn.T + old.t)       # where the rotated-only map misses
    want = resid.mean(0)
    move = damping * want
    mag = float(np.linalg.norm(move))
    if mag > cap_mm:
        move *= cap_mm / mag
    t_new = old.t + move
    before = float(np.sqrt(np.mean(np.sum((P - np.array([old.to_robot(*c) for c in C])) ** 2, 1))))
    new_d = {**d, "phi_deg": round(math.degrees(phi_new), 5), "t": [round(float(v), 4) for v in t_new]}
    after_map = Sheet2Robot(new_d)
    after = float(np.sqrt(np.mean(np.sum((P - np.array([after_map.to_robot(*c) for c in C])) ** 2, 1))))
    out = {"ok": True, "n": len(recs), "rms_before_mm": round(before, 3), "rms_after_mm": round(after, 3),
           "dphi_deg": round(math.degrees(dphi), 4), "dt_mm": [round(float(v), 3) for v in move],
           "centre_before": [round(v, 2) for v in now], "written": False}
    if write:
        src = paths.cfg_path(s2r_name)
        bak = src + time.strftime(".bak_%Y%m%d_%H%M%S")
        if os.path.isfile(src):
            shutil.copy(src, bak)
        hist = list(d.get("refine_history", []))[-20:]
        hist.append({"t": time.strftime("%Y-%m-%d %H:%M:%S"), **{k: out[k] for k in ("n", "rms_before_mm",
                                                                                     "rms_after_mm", "dphi_deg", "dt_mm")}})
        new_d["refine_history"] = hist
        paths.save(s2r_name, new_d)
        out.update(written=True, backup=bak)
    return out


def hook_from_plan(steps: List[dict], **kw) -> HoverServo:
    """HoverServo for a normalised plan: targets from each pick / place step's sheet_xy; wrist colour from 'part'."""
    targets, colours = {}, {}
    for n, s in enumerate(steps):
        if s.get("op") in ("pick", "place") and s.get("sheet_xy") is not None:
            targets[n] = s["sheet_xy"]
            part = str(s.get("part", ""))
            if part.endswith("_cube"):
                colours[n] = part[:-5]
    return HoverServo(targets, colours=colours, **kw)
