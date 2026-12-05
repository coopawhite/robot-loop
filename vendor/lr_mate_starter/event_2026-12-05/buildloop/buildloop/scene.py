"""What the pole cameras see, as a buildloop Scene, and how it compares with a blueprint.

PoleEyes().look(why) grabs fresh pictures from pole cameras A and B, finds the bricks with realcam.find's fitter
(every blob is fitted as a box of each kind, and the two cameras' parallax decides the height), and returns a
Scene: each brick's kind, colour, robot x y yaw and top (mm above PR[21]), plus camera health.  It never moves
anything and never talks to the robot.

Stacks: the finder also tries each kind standing on 38.4, 76.8, ... mm of something (a virtual box from the sheet
to the brick's top: its top face and its whole outline are what the fitter scores, so a brick on a stack of
another colour is found at its true height).  A lower brick under a higher one is hidden and left out.  Known
limit: a stack of two same-colour D2 bricks looks exactly like one D7 (same outline, same top): the colour's kind
list in bricks.json "colours_buildloop" -> "kinds" settles it (yellow = D2 only), and match() uses the
blueprint's expected top when the kind is still in doubt.
"""
from __future__ import annotations

import math
import os
import re
import time
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .colour import load_table, ranges_for
from .types import Blueprint, Grid, Placement, Scene, SeenBrick

COURSE = 38.4
BASES = (0.0, 38.4, 76.8, 115.2)        # first look: what a brick usually stands on (mm above the sheet)
MAX_TOP = None                          # None: from TOUCH's R[13] limit (config/hackathon_cell.json), see top_limit()


def top_limit(up: float = 0.0) -> float:
    """Highest brick top worth looking for, mm above the sheet: TOUCH's R[13] maximum (heights above PR[21];
    500 since 5 Dec 12:06) minus how far the sheet is above PR[21]."""
    from realcam.find import touch_limits
    return float(touch_limits()["r13"][1]) - float(up)


def all_bases(cfg: dict, max_top: float, plate: float = 0.0) -> Tuple[float, ...]:
    """Every base a brick can stand on below max_top: sums of the stackable kinds' heights (38.4 and 76.8 are
    both whole courses, so every course multiple)."""
    hs = sorted({float(k["H"]) for n, k in cfg["kinds"].items() if k.get("stackable", True) and n != "D7_end"})
    step = float(cfg.get("course_mm", COURSE))
    lo = min(hs) if hs else step
    out = {0.0}
    reach = {0.0}
    while reach:
        nxt = {round(b + h, 2) for b in reach for h in hs if b + h + lo + plate <= max_top + 1e-6}
        nxt -= out
        out |= nxt
        reach = nxt
    return tuple(sorted(out | {round(i * step, 2) for i in range(int((max_top - plate - lo) // step) + 1)}))


def near_bases(cfg: dict, tops: Iterable[float], spread: int = 1) -> set:
    """Bases that put some kind's top within `spread` courses of an expected top (mm above the sheet)."""
    step = float(cfg.get("course_mm", COURSE))
    out = set()
    for t in tops:
        for n, k in cfg["kinds"].items():
            b = float(t) - float(k["H"])
            for d in range(-spread, spread + 1):
                v = round(round(b / step + d) * step, 2)
                if v >= 0:
                    out.add(v)
    return out
HIDDEN_MM = 35.0                        # a brick whose centre is this close under a higher one is hidden


# ------------------------------------------------------------------ hypotheses: kinds on stacks
def vname(kind: str, base: float) -> str:
    return kind if base <= 0.05 else f"{kind}+{base:g}"


def parse_vname(name: str) -> Tuple[str, float]:
    m = re.match(r"^(.*)\+([0-9.]+)$", str(name))
    return (m.group(1), float(m.group(2))) if m else (str(name), 0.0)


def hypotheses(cfg: dict, on: Sequence[str], kinds_by_colour: Optional[Dict[str, List[str]]] = None,
               bases: Sequence[float] = BASES, max_top: Optional[float] = MAX_TOP,
               kinds: Optional[Sequence[str]] = None, plate: float = 0.0) -> Dict[str, dict]:
    """bricks.json-style kinds for the fitter: each real kind on each base (a box from the sheet up to its top).
    Boxes with the same footprint and top for one colour are tried once (the lowest base is kept and the
    others are listed in "_alts")."""
    find = list(kinds or cfg.get("find", list(cfg["kinds"])))
    max_top = top_limit() if max_top is None else float(max_top)
    out: Dict[str, dict] = {}
    for colour in on:
        allowed = list((kinds_by_colour or {}).get(colour) or find)
        seen: Dict[tuple, str] = {}
        for base0 in sorted(set(float(b) for b in bases)):
            for kn in allowed:
                k = cfg["kinds"].get(kn)
                if k is None:
                    continue
                if base0 > 0 and (not k.get("stackable", True) or kn == "D7_end"):
                    continue
                base = base0 + plate
                top = base + float(k["H"])
                if top > max_top:
                    continue
                key = (round(float(k["L"]), 1), round(float(k["W"]), 1), round(top, 1))
                name = vname(kn, base)
                if key in seen:
                    out[seen[key]].setdefault("_alts", [])
                    if name not in out[seen[key]]["_alts"]:
                        out[seen[key]]["_alts"].append(name)
                    continue
                seen[key] = name
                if name in out:
                    out[name]["colours"].append(colour)
                    continue
                v = dict(k)
                v.update({"H": top, "colours": [colour], "_real": kn, "_base": base, "_H_real": float(k["H"])})
                out[name] = v
    return out


# ------------------------------------------------------------------ finding
def _find_raw(frames: Dict[str, np.ndarray], cams: Dict[str, dict], cfg: dict, table: dict, on: Sequence[str],
              hyps: Dict[str, dict], colours: Optional[Dict[str, list]] = None, roi_margin_mm: float = 40.0) -> dict:
    """realcam.find.find_bricks, with this camera's colour ranges per camera and the stacked hypotheses."""
    from realcam.find import find_bricks_in_camera, fuse_bricks
    per, allc = {}, []
    for name, img in frames.items():
        if img is None or name not in cams:
            continue
        c = cams[name]
        cols = dict(colours) if colours is not None else ranges_for(table, name)
        got = find_bricks_in_camera(img, c["K"], c["dist"], c["R"], c["t"], hyps, cols, list(on), roi_margin_mm,
                                    min_area=float(cfg.get("_min_area_px", 400)), cam=name)
        per[name] = got
        allc += got
    fused = fuse_bricks(allc)
    _refine(fused, frames, cams, table, on, hyps, colours, float(cfg.get("_min_area_px", 400)))
    return {"bricks": fused, "per_cam": per}


def _occluders(b: dict, fused: List[dict], m: dict) -> List[np.ndarray]:
    """Pixel outlines (in camera model m) of the other bricks nearer the camera whose outline covers part of
    brick b's (bricks straight above or below b - a stack - do not count)."""
    from realcam.geometry import box_corners, project
    C = -m["R"].T @ m["t"]
    hull = lambda o: cv2.convexHull(project(box_corners(o["sheet_x"], o["sheet_y"], o["sheet_yaw"], o["L"], o["W"],
                                                        o["H"]), m["K"], m["dist"], m["R"], m["t"]).astype(np.float32))
    hb = hull(b)
    ab = float(cv2.contourArea(hb))
    db = float(np.linalg.norm(np.array([b["sheet_x"], b["sheet_y"], -b["H"] / 2.0]) - C))
    out = []
    for o in fused:
        if o is b or math.hypot(o["sheet_x"] - b["sheet_x"], o["sheet_y"] - b["sheet_y"]) < HIDDEN_MM:
            continue
        if float(np.linalg.norm(np.array([o["sheet_x"], o["sheet_y"], -o["H"] / 2.0]) - C)) >= db:
            continue
        ho = hull(o)
        inter, _ = cv2.intersectConvexConvex(hb, ho)
        if inter > 0.02 * ab:
            out.append(ho.reshape(-1, 2))
    return out


def _refine(fused: List[dict], frames: Dict[str, np.ndarray], cams: Dict[str, dict], table: dict,
            on: Sequence[str], hyps: Dict[str, dict], colours: Optional[Dict[str, list]] = None,
            min_area: float = 400.0, top_range: Tuple[float, float] = (-8.0, 12.0)) -> None:
    """Second pass over the fused bricks, per camera with the brick's own blob:
    1. a brick partly hidden behind a nearer one is fitted short (its top face looks cut off): fit it again
       with the hidden part of its top not counted (the nearer brick's outline is "don't know");
    2. the top is measured, not just taken from the kind: the box's height is varied (top_range mm round the
       kind's) and the height where the two cameras' fits agree best wins (parallax), so a brick sitting on
       its studs (about +6 mm) or a slightly low one shows.  Bricks seen by one camera, or partly hidden,
       keep the kind's top.
    Same-colour bricks that touch in the picture are still one blob (a limit of the colour finder)."""
    from realcam.find import _Fitter, _circ_mean, brick_blobs, brick_masks
    from realcam.geometry import box_corners, project

    class OccFitter(_Fitter):
        def __init__(self, *a, dc=(), **k):
            super().__init__(*a, **k)
            self.vis = np.ones(self.shape, np.uint8)
            off = np.array([self.x0, self.y0], np.float32)
            for poly in dc:
                cv2.fillConvexPoly(self.vis, np.round((poly - off) * 4).astype(np.int32), 0, cv2.LINE_8, 2)

        def iou(self, x, y, yaw):
            key = (round(x, 2), round(y, 2), round(yaw % self.sym, 2), self.dims[2])
            if key in self.cache:
                return self.cache[key]
            P = box_corners(x, y, yaw, *self.dims)
            self._poly(P[:4], self.buf)
            self._poly(P, self.buf2)
            ntop = float(np.count_nonzero(self.buf))
            tv = self.buf & self.vis
            nt = float(np.count_nonzero(tv))
            cov = float(np.count_nonzero(tv & self.blob)) / nt if nt > 0.25 * ntop and nt > 0 else 0.0
            expl = float(np.count_nonzero(self.buf2 & self.blob)) / self.area if self.area > 0 else 0.0
            v = cov * expl
            self.cache[key] = v
            return v

    def view(m, x, y, H):
        C = -m["R"].T @ m["t"]
        ray = np.array([x, y, -H]) - C
        return math.degrees(math.acos(abs(ray[2]) / np.linalg.norm(ray)))

    def combine(b, fits):
        w = [f["iou"] * max(0.05, math.cos(math.radians(f["view_deg_from_vertical"]))) for f in fits]
        sw = sum(w)
        x = sum(wi * f["sheet_x"] for wi, f in zip(w, fits)) / sw
        y = sum(wi * f["sheet_y"] for wi, f in zip(w, fits)) / sw
        yaw = _circ_mean([f["sheet_yaw"] for f in fits], w, b["sym_deg"])
        spread = max([math.hypot(p["sheet_x"] - q["sheet_x"], p["sheet_y"] - q["sheet_y"])
                      for i, p in enumerate(fits) for q in fits[i + 1:]] or [0.0])
        return x, y, yaw, spread

    blobs_cache: Dict[tuple, list] = {}
    for b in fused:
        k = hyps.get(b["kind"])
        if k is None:
            continue
        L, W, H0, sym = float(k["L"]), float(k["W"]), float(k["H"]), float(k.get("sym_deg", 180.0))
        fitters, fits, hidden = {}, [], False
        for f in b["per_cam"]:
            cam = f["cam"]
            m, img = cams.get(cam), frames.get(cam)
            if m is None or img is None:
                fits.append(f)
                continue
            key = (cam, b["colour"])
            if key not in blobs_cache:
                cols = dict(colours) if colours is not None else ranges_for(table, cam)
                mk = brick_masks(img, cols, [b["colour"]]).get(b["colour"])
                blobs_cache[key] = [] if mk is None else brick_blobs(mk, min_area)
            if not blobs_cache[key]:
                fits.append(f)
                continue
            uv = project(np.array([[f["sheet_x"], f["sheet_y"], -f["H"]]]), m["K"], m["dist"], m["R"], m["t"])[0]
            c = max(blobs_cache[key], key=lambda c: cv2.pointPolygonTest(c, (float(uv[0]), float(uv[1])), True))
            occ = _occluders(b, fused, m)
            ft = OccFitter(c, np.asarray(m["K"], float), np.asarray(m["dist"], float), m["R"], m["t"], max(L, W),
                           img.shape, False, dims=(L, W, H0), sym=sym, mode="topin", dc=occ)
            fitters[cam] = ft
            if occ:
                v, x, y, a = ft.fit(float(f["sheet_x"]), float(f["sheet_y"]), starts=4)
                if v >= 0.45:
                    f = dict(f, sheet_x=x, sheet_y=y, sheet_yaw=a, iou=v, view_deg_from_vertical=view(m, x, y, H0),
                             refit="occluded")
                    hidden = True
            fits.append(f)
        dz = 0.0
        if len(fitters) >= 2 and len(fits) >= 2 and not hidden:      # a half-hidden top is not measured
            def at(h):
                out = []
                for f in fits:
                    ft = fitters.get(f["cam"])
                    if ft is None:
                        out.append(f)
                        continue
                    ft.dims = (L, W, h)
                    v, x, y, a = ft._refine((ft.iou(f["sheet_x"], f["sheet_y"], f["sheet_yaw"]), f["sheet_x"],
                                             f["sheet_y"], f["sheet_yaw"]), 2.0)
                    out.append(dict(f, sheet_x=x, sheet_y=y, sheet_yaw=a, iou=v, H=h,
                                    view_deg_from_vertical=view(cams[f["cam"]], x, y, h)))
                sp = combine(b, out)[3]
                return sum(o["iou"] for o in out) / len(out) - 0.03 * sp, out

            best = None
            for d in np.arange(top_range[0], top_range[1] + 1e-6, 2.0):
                sc_, out = at(H0 + d)
                if best is None or sc_ > best[0]:
                    best = (sc_, float(d), out)
            for d in np.arange(best[1] - 1.5, best[1] + 1.51, 0.5):
                if d < top_range[0] or d > top_range[1]:
                    continue
                sc_, out = at(H0 + d)
                if sc_ > best[0]:
                    best = (sc_, float(d), out)
            _, dz, fits = best
        if not hidden and abs(dz) < 1e-9:
            continue
        x, y, yaw, spread = combine(b, fits)
        b["sheet_x"], b["sheet_y"], b["sheet_yaw"] = round(x, 2), round(y, 2), round(yaw, 1)
        b["disagree_mm"] = round(spread, 2)
        b["H"] = H0 + dz
        b["top_dz"] = round(dz, 2)
        b["per_cam"] = [{kk: (round(vv, 2) if isinstance(vv, float) else vv) for kk, vv in f.items()} for f in fits]
        b["flags"] = [fl for fl in b["flags"] if not fl.startswith("cameras disagree")]
        if len(fits) >= 2 and spread > 6.0:
            b["flags"].append(f"cameras disagree by {spread:.1f} mm")
        if hidden:
            b["flags"].append("partly hidden behind a nearer brick (fitted to the part that shows)")
        if abs(dz) >= 3.0:
            b["flags"].append(f"top {dz:+.1f} mm from the kind's height ({'not pushed down?' if dz > 0 else 'low?'})")


def _robotise(res: dict, hyps: Dict[str, dict], s2r, pr21_z: Optional[float]) -> None:
    """Robot numbers for each fused brick, as realcam.find.find_bricks writes them."""
    from realcam.find import touch_limits, wrap_yaw
    count: Dict[str, int] = {}
    L = touch_limits()
    ref = pr21_z if pr21_z is not None else s2r.pr21_z
    if ref is None:
        ref = s2r.plate_z
    for b in res["bricks"]:
        real, base = parse_vname(b["kind"])
        key = f"{b['colour']}_{real}"
        count[key] = count.get(key, 0) + 1
        b["id"] = f"{key}_{count[key]}"
        X, Y = s2r.to_robot(b["sheet_x"], b["sheet_y"])
        b["x"], b["y"] = round(X, 2), round(Y, 2)
        b["yaw"] = round(wrap_yaw(s2r.yaw_to_robot(b["sheet_yaw"]), b["sym_deg"]), 1)
        b["angle"] = b["yaw"]
        b["plate_z"] = round(s2r.plate_z, 2)
        b["top_z"] = round(s2r.plate_z + b["H"], 2)
        b["height"] = round(s2r.plate_z + b["H"] - ref, 2)
        b["real_kind"], b["base"] = real, base
        b["alts"] = list(hyps.get(b["kind"], {}).get("_alts", []))
        b["in_touch_box"] = bool(L["x"][0] <= X <= L["x"][1] and L["y"][0] <= Y <= L["y"][1] and
                                 L["r13"][0] <= b["height"] <= L["r13"][1])
        if not b["in_touch_box"]:
            b["flags"].append("outside the TOUCH box")


def _seen(b: dict) -> SeenBrick:
    real, base = parse_vname(b["kind"])
    real = b.get("real_kind", real)
    base = float(b.get("base", base))
    flags = list(b.get("flags", []))
    if base > 0:
        flags.append(f"stands on {base:g} mm")
    for a in b.get("alts", []):
        ak, ab = parse_vname(a)
        flags.append(f"or {ak} on {ab:g} mm" if ab > 0 else f"or {ak}")
    return SeenBrick(id=b["id"], kind=real, colour=b.get("colour", "?"), x=float(b["x"]), y=float(b["y"]),
                     yaw=float(b.get("yaw", b.get("angle", 0.0))), top=float(b["height"]),
                     conf=float(b.get("confidence", 1.0)), cams=int(b.get("n_cams", 1)),
                     disagree_mm=float(b.get("disagree_mm", 0.0)), flags=tuple(flags))


def drop_hidden(bricks: Iterable[SeenBrick], near_mm: float = HIDDEN_MM) -> List[SeenBrick]:
    """Leave out bricks whose centre lies under a higher brick (their top face is covered: a fit of their
    visible sides is not trustworthy)."""
    bl = list(bricks)
    return [b for b in bl if not any(o is not b and o.top > b.top + 5.0 and math.hypot(o.x - b.x, o.y - b.y) < near_mm
                                     for o in bl)]


def scene_from_find(find_json: dict, t: Optional[float] = None) -> Scene:
    """A Scene from a find result (realcam `bricks find`'s bricks.json, or this module's raw result).  Bricks
    without robot numbers are left out (with a warning)."""
    warn = list(find_json.get("warnings", []))
    seen = []
    for b in find_json.get("bricks", []):
        if "x" not in b or "height" not in b or b.get("height") is None:
            warn.append(f"{b.get('id', '?')}: no robot numbers (no sheet2robot.json)")
            continue
        seen.append(_seen(b))
    seen = drop_hidden(seen)
    health = dict(find_json.get("health", {}))
    health.setdefault("n_bricks", len(seen))
    if "plate_z" in (find_json.get("bricks") or [{}])[0] and "height" in find_json["bricks"][0]:
        b0 = find_json["bricks"][0]
        health.setdefault("sheet_above_pr21", round(float(b0["height"]) - (float(b0["top_z"]) - float(b0["plate_z"])), 3))
    return Scene(bricks=tuple(seen), t=float(t if t is not None else find_json.get("t", time.time())),
                 health=health, warnings=tuple(warn))


def find_scene(frames: Dict[str, np.ndarray], cams: Dict[str, dict], s2r, cfg: Optional[dict] = None,
               table: Optional[dict] = None, on: Optional[Sequence[str]] = None,
               colours: Optional[Dict[str, list]] = None, pr21_z: Optional[float] = None,
               bases: Optional[Sequence[float]] = None, plate: float = 0.0, kinds: Optional[Sequence[str]] = None,
               raw: Optional[dict] = None, expect: Optional[Iterable[float]] = None,
               max_top: Optional[float] = None) -> Scene:
    """One look at given pictures: Scene (bricks, health without the image files).  colours/on override the
    taught table (teach uses {"any": ...}).  raw: a dict that receives the find result (for pictures).

    Heights: bases=None looks in two steps.  First the low bases (0 .. 115.2) plus those near the expected tops
    (`expect`, mm above the sheet, e.g. the blueprint's tops so far); if any brick then looks doubtful (its best
    height is the highest tried, the cameras disagree, a big blob was not explained), it looks again with every
    course up to max_top (default: TOUCH's R[13] limit, top_limit()).  bases=(...) looks once, at those."""
    from realcam.find import bricks_cfg
    from realcam.sheet import detect_markers
    cfg = cfg or bricks_cfg()
    table = table or load_table(cfg)
    on = list(on or table.get("on") or [])
    kbc = None if colours is not None else table.get("kinds")
    ref = pr21_z if pr21_z is not None else (s2r.pr21_z if s2r.pr21_z is not None else s2r.plate_z)
    up = s2r.plate_z - ref
    max_top = top_limit(up) if max_top is None else float(max_top)
    t0 = time.time()
    passes = 1
    if bases is not None:
        hyps = hypotheses(cfg, on, kbc, bases, max_top, kinds=kinds, plate=plate)
        res = _find_raw(frames, cams, cfg, table, on, hyps, colours)
    else:
        full = all_bases(cfg, max_top, plate)
        first = sorted((set(BASES) | near_bases(cfg, expect or ())) & set(full))
        hyps = hypotheses(cfg, on, kbc, first, max_top, kinds=kinds, plate=plate)
        res = _find_raw(frames, cams, cfg, table, on, hyps, colours)
        hfull = hypotheses(cfg, on, kbc, full, max_top, kinds=kinds, plate=plate)
        if len(hfull) > len(hyps) and _doubtful(res, hyps, frames, cams, cfg, table, on, colours, hfull):
            hyps = hfull
            res = _find_raw(frames, cams, cfg, table, on, hyps, colours)
            passes = 2
    _robotise(res, hyps, s2r, pr21_z)
    if raw is not None:
        raw.update(res)
    seen = drop_hidden(_seen(b) for b in res["bricks"])
    health: Dict[str, object] = {"markers": {}, "cams": sorted(k for k, v in frames.items() if v is not None),
                                 "sheet_above_pr21": round(up, 3), "s2r": s2r.d,
                                 "find_s": round(time.time() - t0, 2), "find_passes": passes,
                                 "max_top": round(max_top, 1)}
    warns: List[str] = []
    for cam, img in frames.items():
        if img is None:
            warns.append(f"camera {cam}: no picture")
            continue
        n = len(detect_markers(img))
        health["markers"][cam] = n
        if n < 8:
            warns.append(f"camera {cam}: only {n} sheet markers seen (its position is from the saved pose)")
    for cam, m in cams.items():
        if "moved_deg" in m:
            health.setdefault("moved_deg", {})[cam] = m["moved_deg"]
            health.setdefault("pose_src", {})[cam] = m.get("pose_src")
            if float(m["moved_deg"]) > 0.5:
                warns.append(f"camera {cam} has moved {m['moved_deg']:.1f} deg since 'locate' (live pose used)")
    health["disagree"] = sum(1 for b in seen if any("disagree" in f for f in b.flags))
    health["one_camera"] = sum(1 for b in seen if b.cams < 2)
    health["kind_uncertain"] = sum(1 for b in seen if any(f.startswith("kind uncertain") for f in b.flags))
    health["n_bricks"] = len(seen)
    if health["disagree"]:
        warns.append(f"{health['disagree']} brick(s): the cameras disagree on the position")
    return Scene(bricks=tuple(seen), t=time.time(), health=health, warnings=tuple(warns))


def _doubtful(res: dict, hyps: Dict[str, dict], frames, cams, cfg: dict, table: dict, on: Sequence[str],
              colours: Optional[Dict[str, list]], full: Optional[Dict[str, dict]] = None) -> bool:
    """Should the finder look again with taller hypotheses?  Yes if a brick's best height is the tallest one
    tried for its colour and outline (the truth may be taller), the cameras disagree, the kind is uncertain,
    or a big colour blob in a picture was explained by no hypothesis at all."""
    from realcam.find import brick_blobs, brick_masks
    def tallest(hs):
        t: Dict[tuple, float] = {}
        for n, k in hs.items():
            for c in k["colours"]:
                key = (c, round(float(k["L"]), 1), round(float(k["W"]), 1))
                t[key] = max(t.get(key, 0.0), float(k["H"]))
        return t
    tried, could = tallest(hyps), tallest(full or hyps)
    for b in res["bricks"]:
        k = hyps.get(b["kind"], {})
        key = (b["colour"], round(float(k.get("L", 0)), 1), round(float(k.get("W", 0)), 1))
        if float(k.get("H", 0)) >= tried.get(key, 0.0) - 0.1 and could.get(key, 0.0) > tried.get(key, 0.0) + 0.1:
            return True
        if b["disagree_mm"] > 6.0 or any(f.startswith("kind uncertain") for f in b["flags"]):
            return True
    min_area = 4.0 * float(cfg.get("_min_area_px", 400))
    for cam, img in frames.items():
        if img is None or cam not in cams:
            continue
        cols = dict(colours) if colours is not None else ranges_for(table, cam)
        n = sum(len(brick_blobs(m, min_area)) for m in brick_masks(img, cols, list(on)).values())
        listed = sum(1 for d in (res.get("per_cam") or {}).get(cam, []) if d["blob_px"] >= min_area)
        if n > listed:
            return True
    return False


def scene_to_find(scene: Scene) -> dict:
    """The bricks of a Scene as a realcam find result (what realarm.brickplan.World.from_find reads); the
    base under a stacked brick goes in via top_z - plate_z - H."""
    from realcam.find import bricks_cfg
    cfg = bricks_cfg()
    s2r = (scene.health or {}).get("s2r") or {}
    plate_z = float(s2r.get("plate_z", 0.0))
    up = float((scene.health or {}).get("sheet_above_pr21", 0.0))
    out = []
    for b in scene.bricks:
        k = cfg["kinds"].get(b.kind, {})
        out.append({"id": b.id, "kind": b.kind, "colour": b.colour, "L": k.get("L"), "W": k.get("W"), "H": k.get("H"),
                    "sym_deg": k.get("sym_deg", 180.0), "x": b.x, "y": b.y, "yaw": b.yaw, "angle": b.yaw,
                    "height": b.top, "plate_z": plate_z, "top_z": plate_z + b.top - up,
                    "confidence": b.conf, "n_cams": b.cams, "disagree_mm": b.disagree_mm, "flags": list(b.flags)})
    return {"bricks": out, "warnings": list(scene.warnings)}


# ------------------------------------------------------------------ the eyes
class PoleEyes:
    """Eyes for buildloop: look(why) -> Scene from pole cameras A and B.

    frames_fn(): {"A": img, "B": img} (tests, saved pictures); default: the cameras in realcam/cams.json, kept
    open and read by background threads (realcam.cameras.FreshCams), so every look uses pictures taken after
    it was asked for.  models_fn(frames): camera models (default realcam.cameras.cam_models, which re-solves
    each camera's pose from the sheet markers in the picture).  s2r: Sheet2Robot or dict (default
    realcam/sheet2robot.json).  grid: a Grid to attach to every Scene, or "baseplate" to look for the D5
    baseplate each time.  session: name of runs/buildloop/<session>/looks/ for the annotated pictures."""

    def __init__(self, frames_fn: Optional[Callable[[], Dict[str, np.ndarray]]] = None, models_fn=None, s2r=None,
                 cfg: Optional[dict] = None, table: Optional[dict] = None, on: Optional[Sequence[str]] = None,
                 pr21_z: Optional[float] = None, grid=None, session: Optional[str] = None,
                 out_dir: Optional[str] = None, save_images: bool = True,
                 bases: Optional[Sequence[float]] = None, roles=("A", "B"), timeout: float = 2.0,
                 max_top: Optional[float] = None):
        from realcam import paths
        from realcam.calib import Sheet2Robot
        from realcam.find import bricks_cfg
        if s2r is None:
            d = paths.load("sheet2robot.json")
            if d is None:
                raise RuntimeError("no realcam/sheet2robot.json: run  python -m realcam sheet2robot")
            s2r = d
        self.s2r = s2r if isinstance(s2r, Sheet2Robot) else Sheet2Robot(s2r)
        self.cfg = cfg or bricks_cfg()
        self.table = table or load_table(self.cfg)
        self.on = list(on or self.table.get("on") or [])
        self.pr21_z = pr21_z
        self.grid = grid
        self.frames_fn, self.models_fn = frames_fn, models_fn
        self.bases = None if bases is None else tuple(bases)
        self.max_top = max_top
        self.expect_tops: Tuple[float, ...] = ()     # the loop may set this: tops (mm above the sheet) it expects
        self.roles, self.timeout = tuple(roles), float(timeout)
        self.session = session or time.strftime("%Y%m%d_%H%M%S")
        self.out_dir = out_dir or os.path.join(paths.ROOT, "runs", "buildloop", self.session)
        self.save_images = save_images
        self.n = 0
        self.cams = None
        self.last = None                 # (frames, raw find result, Scene) of the last look

    def frames(self) -> Dict[str, np.ndarray]:
        if self.frames_fn is not None:
            return self.frames_fn()
        if self.cams is None:
            from realcam.cameras import FreshCams, cams_cfg, open_role
            cfg = cams_cfg()
            self.cams = FreshCams({r: open_role(r, cfg)[0] for r in self.roles})
        frames, _ = self.cams.fresh_frames(None, self.timeout)
        return frames

    def models(self, frames):
        if self.models_fn is not None:
            return self.models_fn(frames)
        from realcam.cameras import cam_models
        return cam_models(frames)

    def look(self, why: str = "", expect: Optional[Iterable[float]] = None) -> Scene:
        """expect: tops (mm above the sheet) the loop expects, e.g. each placed brick's base + H; heights near
        them are tried first (default: self.expect_tops).  Taller heights up to TOUCH's limit are tried when the
        first try looks doubtful."""
        self.n += 1
        expect = tuple(expect if expect is not None else self.expect_tops)
        frames = self.frames()
        cams = self.models(frames) if frames else {}
        if not cams:
            sc = Scene(bricks=(), t=time.time(), health={"markers": {}, "cams": sorted(frames)},
                       warnings=("no camera picture or no camera pose (python -m realcam locate)",))
            self.last = (frames, {}, sc)
            return sc
        grid = self.grid
        plate = 0.0
        warns: List[str] = []
        if grid == "baseplate":
            from .grid import detect_baseplate
            grid = detect_baseplate(frames, cams, self.s2r, self.cfg, table=self.table)
            if grid is None:
                warns.append("baseplate not found: building on the sheet grid")
        raw: dict = {}
        bases = self.bases
        if isinstance(grid, Grid) and grid.source == "baseplate":
            plate = grid.surface                    # bricks may stand on the baseplate: +9.6 mm bases as well
            up = self.s2r.plate_z - (self.pr21_z if self.pr21_z is not None else
                                     (self.s2r.pr21_z if self.s2r.pr21_z is not None else self.s2r.plate_z))
            mt = top_limit(up) if self.max_top is None else self.max_top
            b0 = self.bases if self.bases is not None else all_bases(self.cfg, mt)
            bases = tuple(sorted(set(b0) | {b + plate for b in b0}))
        sc = find_scene(frames, cams, self.s2r, self.cfg, self.table, self.on, pr21_z=self.pr21_z,
                        bases=bases, raw=raw, expect=expect, max_top=self.max_top)
        images = self._save(frames, raw, sc, why) if self.save_images else ()
        sc = Scene(bricks=sc.bricks, grid=grid if isinstance(grid, Grid) else None, t=sc.t,
                   health=dict(sc.health, look=self.n, why=why), images=tuple(images),
                   warnings=tuple(list(sc.warnings) + warns))
        self.last = (frames, raw, sc)
        return sc

    def _save(self, frames, raw, sc: Scene, why: str) -> List[str]:
        from realcam.find import annotate_bricks
        d = os.path.join(self.out_dir, "looks")
        os.makedirs(d, exist_ok=True)
        tag = re.sub(r"[^A-Za-z0-9_-]+", "_", why)[:40].strip("_") or "look"
        out = []
        for cam, img in frames.items():
            if img is None:
                continue
            a = img.copy()
            annotate_bricks(a, (raw.get("per_cam") or {}).get(cam, []), raw.get("bricks"))
            y = a.shape[0] - 20
            for w in reversed(sc.warnings):
                cv2.putText(a, w[:110], (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                y -= 26
            p = os.path.join(d, f"{self.n:03d}_{tag}_{cam}.jpg")
            cv2.imwrite(p, a, [cv2.IMWRITE_JPEG_QUALITY, 85])
            out.append(p)
        return out

    def close(self):
        if self.cams is not None:
            self.cams.close()
            self.cams = None


# ------------------------------------------------------------------ the scene against a blueprint
def _wrap(a: float, p: float) -> float:
    v = (float(a) + p / 2.0) % p - p / 2.0
    return v


def target(bp: Blueprint, p: Placement) -> Tuple[float, float, float]:
    """Robot x, y, yaw of a placement (build frame -> robot)."""
    ox, oy, oyaw = bp.origin
    a = math.radians(oyaw)
    return (ox + math.cos(a) * p.u - math.sin(a) * p.v, oy + math.sin(a) * p.u + math.cos(a) * p.v, oyaw + p.yaw)


def match(scene: Scene, blueprint: Blueprint, built: Dict[int, str], kinds_cfg: Optional[dict] = None,
          near_mm: float = 60.0, top_tol: float = 12.0, xy_ok: float = 4.75, yaw_ok: float = 3.0,
          top_ok: float = 3.4) -> Dict[int, dict]:
    """For each placement: the best seen brick of the right kind and colour near its target.

    Returns {placement index: {"status": "present" | "missing" | "wrong_kind", "brick_id", "err_xy",
    "err_yaw" (mod the kind's symmetry), "err_top" (+ = too high, e.g. not pushed down on its studs), "dx", "dy"
    (seen - wanted, robot mm), "want": [x, y, yaw, top], "seen": [...] or None, "built": bool,
    "inferred": bool (hidden under a higher placement that is present), "ok": bool (within xy_ok, yaw_ok,
    top_ok), "note"}.  Tops are compared above the sheet.  `built` {placement index: brick id} says which
    placements have been put down so far (others are reported too; usually "missing")."""
    from realcam.find import bricks_cfg
    kc = (kinds_cfg or bricks_cfg())["kinds"]
    up = float((scene.health or {}).get("sheet_above_pr21", 0.0))
    above: Dict[int, List[int]] = {}
    for p in blueprint.placements:
        for s in p.supports:
            above.setdefault(s, []).append(p.index)

    def want(p):
        x, y, yaw = target(blueprint, p)
        return x, y, yaw, p.base + float(kc[p.kind]["H"])

    def fp(kind):
        k = kc.get(kind, {})
        return tuple(sorted((round(float(k.get("L", 0)), 1), round(float(k.get("W", 0)), 1))))

    used: set = set()
    out: Dict[int, dict] = {}
    for p in sorted(blueprint.placements, key=lambda q: -q.base):
        x, y, yaw, top = want(p)
        sym = float(kc[p.kind].get("sym_deg", 180.0))
        rec = {"status": "missing", "brick_id": None, "err_xy": None, "err_yaw": None, "err_top": None, "dx": None,
               "dy": None, "want": [round(x, 2), round(y, 2), round(yaw, 2), round(top, 2)], "seen": None,
               "built": p.index in built, "inferred": False, "ok": False, "note": ""}
        cands = []
        for b in scene.bricks:
            d = math.hypot(b.x - x, b.y - y)
            if d > near_mm:
                continue
            bt = b.top - up
            right_fp = fp(b.kind) == fp(p.kind)
            right_col = p.colour is None or b.colour == p.colour
            right_top = abs(bt - top) <= top_tol
            cands.append((b, d, bt, right_fp and right_col and right_top, right_fp, right_col, right_top))
        good = sorted([c for c in cands if c[3] and c[0].id not in used], key=lambda c: c[1])
        if good:
            b, d, bt, *_ = good[0]
            used.add(b.id)
            rec.update(status="present", brick_id=b.id, err_xy=round(d, 2),
                       err_yaw=round(_wrap(b.yaw - yaw, sym), 2), err_top=round(bt - top, 2),
                       dx=round(b.x - x, 2), dy=round(b.y - y, 2),
                       seen=[round(b.x, 2), round(b.y, 2), round(b.yaw, 2), round(bt, 2)])
            if b.kind != p.kind:
                rec["note"] = f"seen as {b.kind}; same outline and top, taken as the {p.kind} asked for"
            rec["ok"] = bool(d <= xy_ok and abs(rec["err_yaw"]) <= yaw_ok and abs(rec["err_top"]) <= top_ok)
        else:
            cover = _covering(p.index, above, out)
            wrong = [c for c in cands if c[2] > p.base + top_tol]          # not just a brick under this one
            under = [b for b in scene.bricks if b.top - up <= p.base + top_tol and _overlap(p, (x, y, yaw), b, kc)]
            if cover is not None:
                rec.update(status="present", inferred=True, note=f"hidden under placement {cover}, which is there")
            elif wrong:
                c = min(wrong, key=lambda c: c[1])
                b, d, bt = c[0], c[1], c[2]
                why = [w for w, ok in (("colour", c[5]), ("outline", c[4]), ("height", c[6])) if not ok]
                rec.update(status="wrong_kind", brick_id=b.id, err_xy=round(d, 2), err_top=round(bt - top, 2),
                           dx=round(b.x - x, 2), dy=round(b.y - y, 2),
                           seen=[round(b.x, 2), round(b.y, 2), round(b.yaw, 2), round(bt, 2)],
                           note=f"{b.id} ({b.colour} {b.kind}, top {bt:.0f}) is there: wrong {', '.join(why) or 'brick'}")
            elif under and p.base > 0:
                rec["note"] = "only the brick(s) below are there"
        out[p.index] = rec
    return {i: out[i] for i in sorted(out)}


def _overlap(p: Placement, pose, b: SeenBrick, kc: dict, shrink: float = 4.0) -> bool:
    """Does seen brick b's footprint overlap placement p's (at robot pose x, y, yaw)?  Square-on approximation
    (each footprint turned to the nearer of 0 / 90 degrees against the other)."""
    kp, kb = kc.get(p.kind, {}), kc.get(b.kind, {})
    Lp, Wp = float(kp.get("L", 0)), float(kp.get("W", 0))
    Lb, Wb = float(kb.get("L", 0)), float(kb.get("W", 0))
    x, y, yaw = pose
    a = math.radians(yaw)
    du = math.cos(a) * (b.x - x) + math.sin(a) * (b.y - y)
    dv = -math.sin(a) * (b.x - x) + math.cos(a) * (b.y - y)
    if abs(_wrap(b.yaw - yaw, 180.0)) > 45.0:
        Lb, Wb = Wb, Lb
    return abs(du) < (Lp + Lb) / 2.0 - shrink and abs(dv) < (Wp + Wb) / 2.0 - shrink


def _covering(i: int, above: Dict[int, List[int]], done: Dict[int, dict]) -> Optional[int]:
    """A placement sitting (directly or higher up) on placement i that was seen present, or None."""
    stack = list(above.get(i, []))
    seen = set()
    while stack:
        j = stack.pop()
        if j in seen:
            continue
        seen.add(j)
        r = done.get(j)
        if r is not None and r["status"] == "present":
            return j
        stack += above.get(j, [])
    return None
