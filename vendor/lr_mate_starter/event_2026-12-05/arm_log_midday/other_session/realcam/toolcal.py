"""Tool-marker calibration: where is the CUP relative to tool markers 48 / 49?

    python -m realcam.toolcal              guided calibration (jog, press Enter, repeat; d = done)
    python -m realcam.toolcal --marker 14  ... guided to sheet marker 14's centre instead of the PR[21] point
    python -m realcam.toolcal --check      acceptance test: where the cameras think the cup is vs the robot
    python -m realcam.toolcal --visible    which of 48 / 49 each pole camera sees now, and how big (px)
    python -m realcam.toolcal --resolve runs/realcam/toolcal_<stamp>/samples.jsonl   re-solve saved samples

READ-ONLY on the robot: realcam.robotlink.RobotReader (HTTP GET of /KCL/show curpos, PR[21]) only.  It never
writes a register and never moves anything: Alastair jogs on the pendant (T1, deadman).

Why: realcam/servo.py measured the cup as the MIDPOINT of 48 and 49, but the 5 Dec real-arm logs show the cup
~8-12 mm from it, always the same way relative to the bar.  The offset turns with the wrist, so it is stored in
the marker PAIR frame: ex = unit vector 48 -> 49 in sheet XY, ey = ex turned +90 deg,
    cup = midpoint + a ex + b ey          tool.json "cup_offset": {"v": [a, b], "n", "rms_mm", ...}

Each sample: the robot's curpos (flange pose; tool 1 = flange, tool axis vertical, W -180 P 0) and FRESH
pictures from pole cameras A and B (realcam.cameras.FreshCams: only frames taken after Enter + settle).
  true cup sheet XY  = sheet2robot.to_sheet(flange X, Y)     (the cup is on the flange axis, pointing down)
                       (--truth point: the named point instead, when the cup is touching it dead centre)
  cup height         = flange Z - real_z_offset_mm (250.283) - sheet surface (-325, kit cup-tip frame)
  marker centres     = triangulated (both cameras) or one camera + the marker's height (pass 1 below)
Pass 1: each marker's height above the cup tip = -(marker z) - cup height, from triangulated samples (else the
single-marker pose, coarse); the median goes to tool.json marker_above_cup_each / marker_above_cup_mm.
Pass 2: markers again with those heights; per sample [a, b] = ((true cup - midpoint) . ex, . ey); the mean
over samples is saved, with its spread.  Per-marker offsets to the true cup (servo's one-marker fallback) are
saved in axis_offset, tagged "to": "cup".  A fit with a constant sheet-XY bias (needs wrist angles >= 60 deg
apart) is reported: a big bias means the cameras or sheet2robot are off, not the tool.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sys
import time
from typing import Callable, Dict, List, Optional

import cv2
import numpy as np

from . import paths
from . import servo as SV
from .calib import Sheet2Robot
from .sheet import detect_markers, marker_centre

HOST = "192.168.1.10"
GOOD_MM = 2.0                 # --check: under this is good
WPR_WARN_DEG = 0.3            # tool tilt that costs ~1.3 mm at the cup tip (250 mm)
WPR_REFUSE_DEG = 1.0
MOVE_TOL_MM = 0.3             # the arm must not move while a sample is taken
BIAS_WARN_MM = 1.5
MIN_SPAN_FIT_DEG = 60.0


# ------------------------------------------------------------------ cell numbers
def cell_z() -> dict:
    """real_z_offset_mm (flange -> cup tip) and the sheet surface Z in the kit's cup-tip frame."""
    try:
        h = paths.hackathon_cfg()
        off = float(h["controller_limits"]["touch"]["real_z_offset_mm"])
        sheet = float((h.get("pr21_mm") or {}).get("z", -325.0))
    except (OSError, KeyError, TypeError, ValueError):
        off, sheet = 250.283, -325.0
    return {"real_z_offset_mm": off, "sheet_kit_z": sheet}


def cup_height(flange_z: float, zc: Optional[dict] = None) -> float:
    """Cup tip height above the sheet (mm) for a curpos (flange) Z."""
    zc = zc or cell_z()
    return float(flange_z) - zc["real_z_offset_mm"] - zc["sheet_kit_z"]


def _ang180(a: float) -> float:
    return (float(a) + 180.0) % 360.0 - 180.0


def tilt_deg(pose) -> float:
    """How far the tool axis is from straight down (W -180 / +180, P 0), degrees (small-angle)."""
    w = abs(_ang180(float(pose[3]) - 180.0))
    return float(math.hypot(w, _ang180(float(pose[4]))))


def load_s2r() -> Sheet2Robot:
    d = paths.load("sheet2robot.json")
    if not d:
        raise SystemExit("no realcam/sheet2robot.json: touch the sheet first (python -m realcam sheet2robot)")
    return Sheet2Robot(d)


def known_point(s2r: Sheet2Robot, marker: Optional[int] = None, reader=None) -> dict:
    """The point to put the cup over / touch: a sheet marker centre, else the sheet point under PR[21]."""
    if marker is not None:
        sx, sy = marker_centre(int(marker))
        return {"name": f"sheet marker {int(marker)} centre", "sheet_xy": [sx, sy],
                "robot_xy": list(s2r.to_robot(sx, sy))}
    pr = s2r.d.get("pr21")
    src = "sheet2robot.json pr21"
    if pr is None and reader is not None:
        try:
            pr = reader.pr(21)
            src = "PR[21] read from the robot"
        except Exception:                       # noqa: BLE001
            pr = None
    if pr is None:
        p = paths.hackathon_cfg().get("pr21_mm") or {}
        pr = [p.get("x"), p.get("y")]
        src = "config pr21_mm"
    sx, sy = s2r.to_sheet(float(pr[0]), float(pr[1]))
    return {"name": f"the sheet point under PR[21] ({src})", "sheet_xy": [sx, sy],
            "robot_xy": [float(pr[0]), float(pr[1])]}


# ------------------------------------------------------------------ cameras
class Eyes:
    """Pole cameras A and B read by realcam.cameras.FreshCams: frames() gives only pictures taken after now +
    settle_s.  open_fn(role) -> capture or None (default realcam.cameras.open_role)."""

    def __init__(self, roles=("A", "B"), open_fn=None, settle_s: Optional[float] = None,
                 timeout_s: Optional[float] = None):
        from .cameras import FreshCams, cams_cfg, open_role
        tc = SV.tool_cfg()
        self.settle_s = float(settle_s if settle_s is not None else tc.get("settle_s", SV.SETTLE_S))
        self.timeout_s = float(timeout_s if timeout_s is not None else tc.get("fresh_timeout_s", SV.FRESH_TIMEOUT_S))
        caps = {}
        cfg = cams_cfg() if open_fn is None else {}
        for r in roles:
            try:
                if open_fn is not None:
                    caps[r] = open_fn(r)
                elif r in cfg:
                    caps[r] = open_role(r, cfg)[0]
                else:
                    caps[r] = None
            except SystemExit as e:
                print(f"camera {r}: {e}")
                caps[r] = None
        self.cams = FreshCams(caps)
        self.roles = tuple(roles)

    def frames(self):
        return self.cams.fresh_frames(time.monotonic() + self.settle_s, self.timeout_s)

    def close(self):
        self.cams.close()


def default_models(frames):
    from .cameras import cam_models
    return cam_models({r: f for r, f in frames.items() if r in ("A", "B") and f is not None}, relocate=True)


def tool_dets(frames) -> Dict[str, Dict[int, np.ndarray]]:
    return {r: SV.detect_tool(f) for r, f in frames.items() if r in ("A", "B") and f is not None}


def marker_px(corners) -> float:
    c = np.asarray(corners, float)
    return float(np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)]))


# ------------------------------------------------------------------ samples
def take_sample(reader, frames_fn: Callable, models_fn: Callable, n_frames: int = 3,
                zc: Optional[dict] = None) -> dict:
    """curpos before and after, n_frames fresh looks from A and B (detections + camera models)."""
    p0 = [float(v) for v in reader.curpos()]
    looks, last, info = [], {}, {}
    for _ in range(max(1, int(n_frames))):
        fr, info = frames_fn()
        fr = {r: f for r, f in fr.items() if r in ("A", "B") and f is not None}
        models = models_fn(fr) if fr else {}
        looks.append({"dets": tool_dets(fr), "models": models})
        last = fr
    p1 = [float(v) for v in reader.curpos()]
    moved = float(np.linalg.norm(np.subtract(p1[:3], p0[:3])))
    return {"t": time.time(), "pose": p0, "pose_after": p1, "moved_mm": round(moved, 3),
            "cup_h": round(cup_height(p0[2], zc), 3), "tilt_deg": round(tilt_deg(p0), 3), "looks": looks,
            "frames_info": info, "_frames": last}


def seen_summary(sample: dict) -> Dict[str, List[int]]:
    """{role: [ids seen in every look]}"""
    out: Dict[str, set] = {}
    for lk in sample["looks"]:
        for r, d in lk["dets"].items():
            if r in out:
                out[r] &= set(d)
            else:
                out[r] = set(d)
    return {r: sorted(int(i) for i in v) for r, v in out.items()}


def sample_problem(s: dict) -> Optional[str]:
    if s["moved_mm"] > MOVE_TOL_MM:
        return f"the arm moved {s['moved_mm']:.2f} mm while the pictures were taken: hold still and redo"
    if s["tilt_deg"] > WPR_REFUSE_DEG:
        return (f"the tool is tilted {s['tilt_deg']:.2f} deg (W {s['pose'][3]:.2f} P {s['pose'][4]:.2f}): keep "
                "W -180 P 0 (only turn the wrist, J6 / R)")
    return None


# ------------------------------------------------------------------ solve
def _truth(s: dict, s2r: Sheet2Robot, truth: str, point: Optional[dict]) -> np.ndarray:
    if truth == "point":
        if point is None:
            raise ValueError("--truth point needs a known point")
        return np.asarray(point["sheet_xy"], float)
    return np.asarray(s2r.to_sheet(s["pose"][0], s["pose"][1]), float)


def _heights(samples: List[dict], tcfg: dict) -> dict:
    tc0 = dict(tcfg, marker_above_cup_mm=None, marker_above_cup_each={}, cup_offset=None)
    vals: Dict[int, Dict[str, List[float]]] = {}
    for s in samples:
        for lk in s["looks"]:
            mk = SV.marker_points_from_dets(lk["dets"], lk["models"], None, tc0)
            for i, m in mk.items():
                if i not in SV.TOOL_IDS:
                    continue
                key = "triangulated" if m["method"] == "triangulated" else "pose"
                vals.setdefault(i, {"triangulated": [], "pose": []})[key].append(-float(m["centre"][2]) - s["cup_h"])
    out = {}
    for i, v in vals.items():
        use, how = (v["triangulated"], "triangulated") if v["triangulated"] else (v["pose"], "single-marker pose")
        if use:
            out[i] = {"mm": round(float(np.median(use)), 2), "n": len(use), "spread_mm": round(float(np.std(use)), 2),
                      "how": how}
    return out


def solve(samples: List[dict], s2r: Sheet2Robot, tcfg: Optional[dict] = None, truth: str = "robot",
          point: Optional[dict] = None) -> dict:
    """The pair-frame cup offset, marker heights and per-marker offsets from samples (see the module doc)."""
    tcfg = dict(tcfg if tcfg is not None else SV.tool_cfg())
    good = [s for s in samples if sample_problem(s) is None]
    res = {"ok": False, "n_samples": len(samples), "n_used": 0, "truth": truth}
    if not good:
        res["reason"] = "no usable samples"
        return res
    hts = _heights(good, tcfg)
    res["marker_heights"] = {str(i): h for i, h in sorted(hts.items())}
    each = {str(i): h["mm"] for i, h in hts.items()}
    common = round(float(np.mean(list(each.values()))), 2) if each else tcfg.get("marker_above_cup_mm")
    res["marker_above_cup_mm"] = common
    tc2 = dict(tcfg, marker_above_cup_mm=common, marker_above_cup_each=each or tcfg.get("marker_above_cup_each"),
               cup_offset=None)
    rows, per_marker = [], {48: [], 49: []}
    for k, s in enumerate(good):
        T = _truth(s, s2r, truth, point)
        vs, mids, exs, eys, meths = [], [], [], [], set()
        for lk in s["looks"]:
            mk = SV.marker_points_from_dets(lk["dets"], lk["models"], s["cup_h"], tc2)
            for i in SV.TOOL_IDS:
                if i in mk:
                    ex, ey = SV._frame2d(mk[i]["corners"])
                    d = T - mk[i]["centre"][:2]
                    per_marker[i].append([float(d @ ex), float(d @ ey)])
            if all(i in mk for i in SV.TOOL_IDS):
                mid = (mk[48]["centre"][:2] + mk[49]["centre"][:2]) / 2.0
                ex, ey = SV.pair_frame(mk[48]["centre"], mk[49]["centre"])
                d = T - mid
                vs.append([float(d @ ex), float(d @ ey)])
                mids.append(mid)
                exs.append(ex)
                eys.append(ey)
                meths.update(mk[i]["method"] for i in SV.TOOL_IDS)
        if vs:
            ex = np.mean(exs, 0)
            ex /= np.linalg.norm(ex)
            rows.append({"k": k, "v": np.mean(vs, 0), "mid": np.mean(mids, 0), "ex": ex,
                         "ey": np.array([-ex[1], ex[0]]), "truth": T, "angle_deg": math.degrees(math.atan2(ex[1], ex[0])),
                         "wrist_r": s["pose"][5], "cup_h": s["cup_h"], "methods": sorted(meths), "n_looks": len(vs)})
    res["per_marker"] = {}
    for i, L in per_marker.items():
        if L:
            A = np.asarray(L)
            m = A.mean(0)
            res["per_marker"][str(i)] = {"v": [round(float(x), 3) for x in m], "n": len(L),
                                         "spread_mm": round(float(np.sqrt(np.mean(np.sum((A - m) ** 2, 1)))), 3)}
    res["n_used"] = len(rows)
    if not rows:
        res["reason"] = ("markers 48 and 49 were never both measured: run MARKER_CHECK.bat and turn the wrist / "
                         "move the cameras until both cameras see both markers (or at least one each)")
        return res
    V = np.array([r["v"] for r in rows])
    v = V.mean(0)
    spread = np.sqrt(np.sum((V - v) ** 2, 1))
    errs = []
    for r in rows:
        pred = r["mid"] + v[0] * r["ex"] + v[1] * r["ey"]
        errs.append(float(np.linalg.norm(pred - r["truth"])))
    ang = np.array([r["angle_deg"] for r in rows])
    rel = np.array([_ang180(a - ang[0]) for a in ang])
    span = float(rel.max() - rel.min())
    res.update(ok=True, v=[round(float(x), 3) for x in v], n=len(rows),
               rms_mm=round(float(np.sqrt(np.mean(np.square(errs)))), 3), max_mm=round(float(max(errs)), 3),
               spread_mm=round(float(np.sqrt(np.mean(spread ** 2))), 3), angle_span_deg=round(span, 1),
               offset_mm=round(float(np.linalg.norm(v)), 3),
               samples=[{"k": r["k"], "v": [round(float(x), 3) for x in r["v"]], "err_mm": round(e, 3),
                         "pair_angle_deg": round(r["angle_deg"], 2), "wrist_r_deg": round(float(r["wrist_r"]), 3),
                         "cup_h_mm": round(float(r["cup_h"]), 1), "methods": r["methods"], "looks": r["n_looks"]}
                        for r, e in zip(rows, errs)])
    if len(rows) >= 3 and span >= MIN_SPAN_FIT_DEG:
        A, b = [], []
        for r in rows:
            d = r["truth"] - r["mid"]
            A.append([r["ex"][0], r["ey"][0], 1.0, 0.0])
            A.append([r["ex"][1], r["ey"][1], 0.0, 1.0])
            b += [d[0], d[1]]
        p, *_ = np.linalg.lstsq(np.asarray(A), np.asarray(b), rcond=None)
        rr = np.asarray(A) @ p - np.asarray(b)
        res["bias_fit"] = {"v": [round(float(p[0]), 3), round(float(p[1]), 3)],
                           "bias_sheet_mm": [round(float(p[2]), 3), round(float(p[3]), 3)],
                           "bias_mm": round(float(math.hypot(p[2], p[3])), 3),
                           "rms_mm": round(float(np.sqrt(np.mean(rr.reshape(-1, 2) ** 2) * 2)), 3)}
    res["warnings"] = warnings_for(res)
    return res


def warnings_for(res: dict) -> List[str]:
    w = []
    if not res.get("ok"):
        return w
    if res["n"] < 3:
        w.append(f"only {res['n']} sample(s): take at least 3, at different wrist angles")
    if res["angle_span_deg"] < 30.0:
        w.append(f"wrist angles only {res['angle_span_deg']:.0f} deg apart: turn J6 further (e.g. -40 / +40 / +100 "
                 "around PR[21]'s R 39) so the offset is proven at several angles")
    if res["spread_mm"] > 1.5:
        w.append(f"samples disagree by {res['spread_mm']:.1f} mm rms: markers loose / bent, or a camera moved")
    bf = res.get("bias_fit")
    hts = res.get("marker_heights", {})
    one_cam = bool(hts) and all(h["how"] != "triangulated" for h in hts.values())
    if bf and bf["bias_mm"] > BIAS_WARN_MM:
        w.append(f"cameras / sheet2robot disagree with the robot by {bf['bias_mm']:.1f} mm the same way at every "
                 "wrist angle: " + ("most likely the marker heights (one camera per marker); get both cameras on "
                                    "both markers" if one_cam else "re-run locate (cameras) or re-touch the sheet"))
    if one_cam:
        w.append("marker heights come from single-marker poses (each marker seen by one camera only): +-5 mm; get "
                 "both cameras to see a marker for a better height")
    return w


def apply_result(res: dict, tcfg: Optional[dict] = None) -> dict:
    """tool.json contents with the calibration written in (tcfg: the file's current contents)."""
    new = dict(tcfg if tcfg is not None else (paths.load("tool.json") or {}))
    new.setdefault("size_mm", SV.DEFAULTS["size_mm"])
    new["cup_offset"] = {"v": res["v"], "n": res["n"], "rms_mm": res["rms_mm"], "max_mm": res["max_mm"],
                         "spread_mm": res["spread_mm"], "angle_span_deg": res["angle_span_deg"],
                         "truth": res["truth"], "frame": "pair: ex = unit 48->49 in sheet XY, ey = ex turned +90 deg; "
                                                          "cup = midpoint + v[0] ex + v[1] ey",
                         "when": time.strftime("%Y-%m-%d %H:%M:%S")}
    if res.get("bias_fit"):
        new["cup_offset"]["bias_fit"] = res["bias_fit"]
    if res.get("marker_heights"):
        new["marker_above_cup_each"] = {k: h["mm"] for k, h in res["marker_heights"].items()}
        new["marker_above_cup_mm"] = res["marker_above_cup_mm"]
        new["marker_heights_info"] = res["marker_heights"]
    new["axis_offset"] = {k: {"v": m["v"], "n": min(int(m["n"]), 50), "to": "cup", "spread_mm": m["spread_mm"]}
                          for k, m in res.get("per_marker", {}).items()}
    return new


def save_result(res: dict) -> dict:
    """Back up realcam/tool.json, then write the calibration into it.  {"path", "backup"}"""
    src = paths.cfg_path("tool.json")
    bak = None
    if os.path.isfile(src):
        bak = src + time.strftime(".bak_%Y%m%d_%H%M%S")
        shutil.copy(src, bak)
    p = paths.save("tool.json", apply_result(res, paths.load("tool.json") or {}))
    return {"path": p, "backup": bak}


# ------------------------------------------------------------------ check / visible
def check_sample(s: dict, s2r: Sheet2Robot, tcfg: Optional[dict] = None) -> dict:
    """Where the cameras put the cup (tool.json as it is) vs where the robot says it is (sheet mm)."""
    tcfg = dict(tcfg if tcfg is not None else SV.tool_cfg())
    robot = np.asarray(s2r.to_sheet(s["pose"][0], s["pose"][1]), float)
    cams, mids, hows, meths = [], [], set(), set()
    for lk in s["looks"]:
        mk = SV.marker_points_from_dets(lk["dets"], lk["models"], s["cup_h"], tcfg)
        c = SV.cup_from_markers(mk, dict(tcfg, axis_offset=dict(tcfg.get("axis_offset") or {})), learn=False)
        if c is None:
            continue
        cams.append(np.asarray(c["xy"], float))
        if c.get("midpoint") is not None:
            mids.append(np.asarray(c["midpoint"], float))
        hows.add(c["how"])
        meths.update(c["methods"])
    out = {"robot_sheet_xy": [round(float(v), 2) for v in robot], "cup_h_mm": round(s["cup_h"], 1),
           "wrist_r_deg": round(float(s["pose"][5]), 2), "calibrated": SV.cup_offset(tcfg) is not None,
           "problem": sample_problem(s), "seen": seen_summary(s)}
    if not cams:
        out.update(ok=False, reason="the cameras could not find the cup (markers 48 / 49 not seen)")
        return out
    cam = np.mean(cams, 0)
    d = cam - robot
    rx, ry = s2r.to_robot(*cam)
    out.update(ok=True, cam_sheet_xy=[round(float(v), 2) for v in cam], err_mm=round(float(np.linalg.norm(d)), 2),
               err_sheet_xy=[round(float(v), 2) for v in d],
               err_robot_xy=[round(rx - s["pose"][0], 2), round(ry - s["pose"][1], 2)],
               how=sorted(hows), methods=sorted(meths), good=bool(np.linalg.norm(d) < GOOD_MM))
    if mids:
        out["midpoint_err_mm"] = round(float(np.linalg.norm(np.mean(mids, 0) - robot)), 2)
    return out


def visible_report(frames) -> dict:
    """{role: {"tool": {id: px size}, "sheet_markers": n}} for the pole cameras (no robot, no models)."""
    out = {}
    for r in ("A", "B"):
        f = frames.get(r)
        if f is None:
            out[r] = {"ok": False}
            continue
        d = SV.detect_tool(f)
        out[r] = {"ok": True, "tool": {int(i): round(marker_px(c), 1) for i, c in sorted(d.items())},
                  "sheet_markers": len(detect_markers(f)), "size": [int(f.shape[1]), int(f.shape[0])]}
    return out


def annotate(img, dets: Dict[int, np.ndarray]):
    out = img.copy()
    for i, c in dets.items():
        cv2.polylines(out, [np.round(c).astype(np.int32)], True, (0, 255, 0), 3)
        cx, cy = np.asarray(c).mean(0)
        cv2.putText(out, f"{i} ({marker_px(c):.0f}px)", (int(cx) - 40, int(cy) - 25), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                    (0, 0, 255), 2)
    return out


# ------------------------------------------------------------------ sample files (re-solve later)
def sample_to_json(s: dict) -> dict:
    j = {k: v for k, v in s.items() if not k.startswith("_") and k != "looks"}
    j["looks"] = [{"dets": {r: {str(i): np.asarray(c).tolist() for i, c in d.items()} for r, d in lk["dets"].items()},
                   "models": {r: {k: (np.asarray(v).tolist() if k in ("K", "dist", "R", "t") else v)
                                  for k, v in m.items()} for r, m in lk["models"].items()}}
                  for lk in s["looks"]]
    return j


def sample_from_json(j: dict) -> dict:
    s = dict(j)
    s["looks"] = [{"dets": {r: {int(i): np.asarray(c, float) for i, c in d.items()} for r, d in lk["dets"].items()},
                   "models": {r: {k: (np.asarray(v, float) if k in ("K", "dist", "R", "t") else v)
                                  for k, v in m.items()} for r, m in lk["models"].items()}}
                  for lk in j["looks"]]
    return s


# ------------------------------------------------------------------ CLI
class _Out:
    def __init__(self, log: Optional[str] = None):
        self.f = None
        if log:
            os.makedirs(os.path.dirname(os.path.abspath(log)), exist_ok=True)
            self.f = open(log, "a", encoding="utf-8")
            self.f.write(f"\n===== realcam.toolcal {time.strftime('%Y-%m-%d %H:%M:%S')} {' '.join(sys.argv[1:])}\n")

    def __call__(self, *a):
        s = " ".join(str(x) for x in a)
        print(s, flush=True)
        if self.f:
            self.f.write(s + "\n")
            self.f.flush()

    def close(self):
        if self.f:
            self.f.close()


def _fmt_seen(seen: Dict[str, List[int]]) -> str:
    return ", ".join(f"{r}: {' '.join(map(str, v)) if v else 'none'}" for r, v in sorted(seen.items())) or "no cameras"


def _report(res: dict, out) -> None:
    if not res.get("ok"):
        out(f"NOT CALIBRATED: {res.get('reason')}")
        return
    out("")
    out("=== result")
    out(f"cup offset from the 48/49 midpoint: a = {res['v'][0]:+.2f} mm along 48->49, b = {res['v'][1]:+.2f} mm "
        f"across  (|offset| {res['offset_mm']:.1f} mm)")
    out(f"samples used {res['n']} of {res['n_samples']}; wrist angles span {res['angle_span_deg']:.0f} deg")
    out(f"spread between samples {res['spread_mm']:.2f} mm rms; check error on these samples {res['rms_mm']:.2f} mm "
        f"rms, worst {res['max_mm']:.2f} mm")
    for s in res["samples"]:
        out(f"  sample {s['k'] + 1}: wrist R {s['wrist_r_deg']:7.2f}  cup {s['cup_h_mm']:5.1f} mm up  "
            f"a {s['v'][0]:+6.2f}  b {s['v'][1]:+6.2f}  err {s['err_mm']:.2f} mm  ({', '.join(s['methods'])})")
    for i, h in res.get("marker_heights", {}).items():
        out(f"marker {i}: {h['mm']:.1f} mm above the cup tip ({h['how']}, {h['n']} looks, spread {h['spread_mm']:.1f})")
    bf = res.get("bias_fit")
    if bf:
        out(f"fit with a constant camera/map bias: a {bf['v'][0]:+.2f} b {bf['v'][1]:+.2f}, bias {bf['bias_mm']:.2f} mm "
            f"{bf['bias_sheet_mm']} (sheet XY)")
    for w in res.get("warnings", []):
        out(f"WARNING: {w}")


def _run_folder() -> str:
    d = os.path.join(paths.runs_dir(), f"toolcal_{paths.stamp()}")
    os.makedirs(d, exist_ok=True)
    return d


def _save_imgs(folder: str, tag: str, sample: dict) -> None:
    fr = sample.get("_frames") or {}
    dets = sample["looks"][-1]["dets"] if sample.get("looks") else {}
    for r, f in fr.items():
        cv2.imwrite(os.path.join(folder, f"{tag}_{r}.jpg"), annotate(f, dets.get(r, {})), [cv2.IMWRITE_JPEG_QUALITY, 85])


def cmd_visible(a, eyes, out, input_fn) -> int:
    folder = _run_folder()
    out("Which tool markers (48 / 49) do the pole cameras see?  Read only: nothing moves.")
    out("Aim: BOTH cameras see BOTH markers, each at least ~25 px across (bigger is better).")
    k = 0
    while True:
        fr, info = eyes.frames()
        rep = visible_report(fr)
        k += 1
        for r in ("A", "B"):
            v = rep[r]
            if not v["ok"]:
                out(f"camera {r}: no picture ({info.get(r, {}).get('note', 'not open')})")
                continue
            tool = ", ".join(f"{i}: {px:.0f} px" for i, px in v["tool"].items()) or "NONE"
            out(f"camera {r}: tool markers {tool}   (sheet markers visible {v['sheet_markers']})")
            small = [i for i, px in v["tool"].items() if px < 25]
            if small:
                out(f"  marker(s) {small} small: under 25 px gets unreliable")
            cv2.imwrite(os.path.join(folder, f"visible_{r}.jpg"), annotate(fr[r], SV.detect_tool(fr[r])),
                        [cv2.IMWRITE_JPEG_QUALITY, 85])
        both = all(rep[r]["ok"] and {48, 49} <= set(rep[r]["tool"]) for r in ("A", "B"))
        each = all(any(i in rep[r].get("tool", {}) for r in ("A", "B")) for i in (48, 49))
        out("=> " + ("GOOD: both cameras see both markers (triangulated)" if both else
                     "OK: each marker is seen, but not by both cameras (one-camera answers, less accurate)" if each else
                     "NOT ENOUGH: a marker is not seen by any camera"))
        out(f"pictures: {folder}")
        if a.once or k >= a.max_looks:
            break
        if input_fn("Enter = look again, q = quit: ").strip().lower().startswith("q"):
            break
    return 0


def cmd_check(a, reader, eyes, models_fn, s2r, out, input_fn) -> int:
    folder = _run_folder()
    tcfg = SV.tool_cfg()
    cal = SV.cup_offset(tcfg)
    out("Acceptance check: where the cameras put the cup vs where the robot says it is.  Read only.")
    out("tool.json cup offset: " + (f"{cal} mm (pair frame)" if cal else "NOT CALIBRATED (cameras use the midpoint)"))
    out(f"Good: under {GOOD_MM:.0f} mm at every pose and wrist angle.")
    k, worst = 0, 0.0
    while True:
        s = take_sample(reader, eyes.frames, models_fn, a.frames)
        k += 1
        r = check_sample(s, s2r, tcfg)
        with open(os.path.join(folder, "checks.jsonl"), "a", encoding="utf-8") as f:
            f.write(json.dumps({**r, "pose": s["pose"]}, default=SV._jd) + "\n")
        _save_imgs(folder, f"check{k}", s)
        out(f"check {k}: robot X {s['pose'][0]:.1f} Y {s['pose'][1]:.1f} Z {s['pose'][2]:.1f} R {s['pose'][5]:.2f}  "
            f"cup {r['cup_h_mm']:.0f} mm above the sheet; markers seen {_fmt_seen(r['seen'])}")
        if r.get("problem"):
            out(f"  WARNING: {r['problem']}")
        if not r["ok"]:
            out(f"  {r['reason']}")
        else:
            worst = max(worst, r["err_mm"])
            out(f"  cameras say the cup is {r['err_mm']:.1f} mm from where the robot says "
                f"(robot X {r['err_robot_xy'][0]:+.1f} Y {r['err_robot_xy'][1]:+.1f})  -> "
                f"{'GOOD' if r['good'] else 'NOT GOOD'}   [{', '.join(r['how'])}; {', '.join(r['methods'])}]")
            if "midpoint_err_mm" in r and r["calibrated"]:
                out(f"  (the old midpoint answer would be {r['midpoint_err_mm']:.1f} mm off)")
        if a.once or k >= a.max_looks:
            break
        if input_fn("Jog somewhere else / turn the wrist, then Enter = check again, q = quit: ").strip().lower() \
                .startswith("q"):
            break
    out(f"worst error {worst:.1f} mm over {k} check(s); log {folder}")
    return 0


def cmd_calibrate(a, reader, eyes, models_fn, s2r, out, input_fn) -> int:
    folder = _run_folder()
    zc = cell_z()
    pt = known_point(s2r, a.marker, reader)
    out("TOOL MARKER CALIBRATION.  Read only on the robot: you jog on the pendant, this only reads curpos.")
    out(f"Point: {pt['name']} = sheet ({pt['sheet_xy'][0]:.1f}, {pt['sheet_xy'][1]:.1f}) = robot X "
        f"{pt['robot_xy'][0]:.1f} Y {pt['robot_xy'][1]:.1f}")
    out("For each sample: T1, jog the cup over (or touching) the point, 30-100 mm above the sheet is fine; turn the")
    out("wrist (JOINT jog J6) to a new angle each time, keep W -180 P 0; let go of the jog keys, then press Enter.")
    out("At least 3 samples, wrist angles 60 deg or more apart.  d = done (solve), u = undo last, q = quit.")
    samples: List[dict] = []
    while True:
        cmd = input_fn(f"[{len(samples)} sample(s)] jog, then Enter (d = done, u = undo, q = quit): ").strip().lower()
        if cmd.startswith("q"):
            out("quit: nothing saved")
            return 1
        if cmd.startswith("u"):
            if samples:
                samples.pop()
                out("last sample removed")
            continue
        if cmd.startswith("d"):
            break
        try:
            s = take_sample(reader, eyes.frames, models_fn, a.frames, zc)
        except Exception as e:                      # noqa: BLE001 -- a read problem: say so, keep going
            out(f"could not take the sample: {type(e).__name__}: {e}")
            continue
        p = s["pose"]
        dxy = math.hypot(p[0] - pt["robot_xy"][0], p[1] - pt["robot_xy"][1])
        out(f"sample {len(samples) + 1}: X {p[0]:.1f} Y {p[1]:.1f} Z {p[2]:.1f} W {p[3]:.2f} P {p[4]:.2f} R {p[5]:.2f}; "
            f"cup {s['cup_h']:.0f} mm above the sheet, {dxy:.1f} mm from the point")
        out(f"  markers seen: {_fmt_seen(seen_summary(s))}")
        prob = sample_problem(s)
        if prob:
            out(f"  NOT USED: {prob}")
            continue
        if s["tilt_deg"] > WPR_WARN_DEG:
            out(f"  warning: tool tilted {s['tilt_deg']:.2f} deg")
        samples.append(s)
        _save_imgs(folder, f"sample{len(samples)}", s)
        with open(os.path.join(folder, "samples.jsonl"), "a", encoding="utf-8") as f:
            f.write(json.dumps(sample_to_json(s), default=SV._jd) + "\n")
        r = solve(samples, s2r, truth=a.truth, point=pt)
        if r.get("ok") and r["samples"][-1]["k"] == len(samples) - 1:
            last = r["samples"][-1]
            out(f"  offset this sample: a {last['v'][0]:+.2f} b {last['v'][1]:+.2f} mm; running mean a {r['v'][0]:+.2f} "
                f"b {r['v'][1]:+.2f}, spread {r['spread_mm']:.2f} mm")
        else:
            out("  both markers were not measured in this sample: it only helps the marker heights / one-marker "
                "offsets.  Run MARKER_CHECK.bat if this keeps happening.")
    res = solve(samples, s2r, truth=a.truth, point=pt)
    _report(res, out)
    with open(os.path.join(folder, "result.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, indent=1, default=SV._jd)
    out(f"samples and pictures: {folder}")
    if not res.get("ok"):
        return 1
    if a.no_save:
        out("--no-save: tool.json not changed")
        return 0
    if not a.yes:
        ans = input_fn("Save this to realcam/tool.json (the old file is backed up first)? y/n: ").strip().lower()
        if not ans.startswith("y"):
            out("not saved")
            return 0
    w = save_result(res)
    out(f"saved {w['path']}" + (f" (backup {w['backup']})" if w["backup"] else ""))
    out("Now run TOOL_CHECK.bat at a few poses and wrist angles: under 2 mm is good.")
    return 0


def cmd_resolve(a, s2r, out) -> int:
    samples = []
    with open(a.resolve, encoding="utf-8") as f:
        for line in f:
            if line.strip():
                samples.append(sample_from_json(json.loads(line)))
    pt = known_point(s2r, a.marker) if a.truth == "point" else None
    res = solve(samples, s2r, truth=a.truth, point=pt)
    _report(res, out)
    if res.get("ok") and a.yes and not a.no_save:
        w = save_result(res)
        out(f"saved {w['path']}" + (f" (backup {w['backup']})" if w["backup"] else ""))
    return 0 if res.get("ok") else 1


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="python -m realcam.toolcal", description=__doc__.split("\n\n")[0])
    m = p.add_mutually_exclusive_group()
    m.add_argument("--check", action="store_true", help="acceptance test: cameras' cup vs the robot's (mm)")
    m.add_argument("--visible", action="store_true", help="which of 48/49 each camera sees, and their size (px)")
    m.add_argument("--resolve", metavar="SAMPLES_JSONL", help="re-solve saved samples (no robot, no cameras)")
    p.add_argument("--marker", type=int, default=None, help="guide to this sheet marker's centre (default PR[21] point)")
    p.add_argument("--truth", choices=("robot", "point"), default="robot",
                   help="true cup XY: robot = sheet2robot(curpos XY) (default); point = the named point (touching it)")
    p.add_argument("--host", default=HOST)
    p.add_argument("--frames", type=int, default=3, help="fresh looks per sample (averaged)")
    p.add_argument("--once", action="store_true", help="--check / --visible: one look, no prompts")
    p.add_argument("--max-looks", type=int, default=1000)
    p.add_argument("--yes", action="store_true", help="save without asking")
    p.add_argument("--no-save", action="store_true", help="never write tool.json")
    p.add_argument("--log", default=None, help="also write everything printed to this file")
    return p


def main(argv=None, reader=None, eyes=None, models_fn=None, s2r=None, input_fn=None) -> int:
    a = build_parser().parse_args(argv)
    out = _Out(a.log)
    input_fn = input_fn or input

    def ask(prompt):
        r = input_fn(prompt)
        if out.f:
            out.f.write(f"{prompt}{r}\n")
        return r
    own_eyes = eyes is None
    try:
        if a.resolve:
            return cmd_resolve(a, s2r or load_s2r(), out)
        if eyes is None:
            eyes = Eyes()
        if a.visible:
            return cmd_visible(a, eyes, out, ask)
        s2r = s2r or load_s2r()
        if reader is None:
            from .robotlink import RobotReader
            reader = RobotReader(a.host, timeout=2.0)
        models_fn = models_fn or default_models
        if a.check:
            return cmd_check(a, reader, eyes, models_fn, s2r, out, ask)
        return cmd_calibrate(a, reader, eyes, models_fn, s2r, out, ask)
    except (KeyboardInterrupt, EOFError):
        out("stopped: nothing saved")
        return 1
    finally:
        if own_eyes and eyes is not None:
            eyes.close()
        out.close()


if __name__ == "__main__":
    sys.exit(main())
