"""Brick colours for buildloop: which colour is a pixel, and a teach routine that measures the real bricks.

The table lives in realcam/bricks.json under the key "colours_buildloop" (realcam's own "colours" key is left
alone).  Ranges are OpenCV HSV: H 0..180, S 0..255, V 0..255, written [h_lo, h_hi, s_lo, s_hi, v_lo, v_hi]
(the same layout realcam.find uses).  A camera may have its own ranges ("per_cam"), because camera A and B do
not see colours exactly alike.

Teach (measure, don't guess):  put bricks of ONE colour on the sheet, then

    python -m buildloop.colour teach yellow        (then swap to the khaki bricks:  ... teach khaki)

It finds every coloured brick with a broad "any colour" mask, samples the middle of each top face in each
camera, and writes ranges that keep the colours apart (the hue boundary between yellow and khaki is put halfway
between what was measured).  bricks.json is backed up first (bricks.json.bak_<time>).
"""
from __future__ import annotations

import copy
import json
import math
import os
import shutil
import sys
import time
from typing import Dict, Iterable, List, Optional, Sequence

import cv2
import numpy as np

KEY = "colours_buildloop"

# First values (5 Dec).  khaki: camera A measured top H17-18 S134-158 V138-160.  yellow: NOT measured yet
# (a guess, H21-34): run the teach routine before trusting it.
DEFAULT_TABLE = {
    "_status": "khaki from camera A (5 Dec: top H17-18 S134-158 V138-160); yellow is a first GUESS until "
               "'python -m buildloop.colour teach yellow' has measured it",
    "on": ["yellow", "khaki"],
    "colours": {"yellow": [[21, 34, 120, 255, 120, 255]],
                "khaki": [[13, 20, 115, 210, 110, 225]]},
    "per_cam": {},
    "kinds": {"yellow": ["D2"], "khaki": ["D7", "D7_end"]},
    "_kinds_note": "which brick kinds come in which colour (the 5 Dec set: yellow 2x4 D2, khaki tall D7). "
                   "Fewer kinds = faster finds and stacks that can be told apart. Empty list = any kind.",
    "samples": {},
    "taught": None,
}

# Broad mask for teaching: anything clearly coloured.  The white sheet, the grey table and the black markers
# have low saturation; the aluminium plate (H16 S119 V123) and the orange cube (S100-128) may still pass,
# so keep them off the sheet while teaching.
ANY = [[0, 180, 120, 255, 100, 255]]


# ------------------------------------------------------------------ the table
def bricks_json_path() -> str:
    """The bricks.json realcam.find.bricks_cfg() reads (REALCAM_DIR copy first, then the shipped one)."""
    from realcam import paths
    p = paths.cfg_path("bricks.json")
    return p if os.path.isfile(p) else os.path.join(paths.PKG, "bricks.json")


def load_table(cfg: Optional[dict] = None) -> dict:
    """The colours_buildloop table (defaults filled in for missing keys)."""
    if cfg is None:
        try:
            with open(bricks_json_path(), encoding="utf-8") as f:
                cfg = json.load(f)
        except (OSError, ValueError):
            cfg = {}
    t = copy.deepcopy(DEFAULT_TABLE)
    t.update(copy.deepcopy(cfg.get(KEY) or {}))
    return t


def ranges_for(table: dict, cam: Optional[str] = None) -> Dict[str, list]:
    """{colour: [[h0, h1, s0, s1, v0, v1], ...]} for one camera (its own ranges where taught, else the shared)."""
    if "colours" not in table and all(isinstance(v, list) for v in table.values()):
        return {k: v for k, v in table.items() if not k.startswith("_")}       # already a plain {colour: ranges}
    out = {k: v for k, v in (table.get("colours") or {}).items() if not k.startswith("_")}
    if cam is not None:
        out.update({k: v for k, v in ((table.get("per_cam") or {}).get(cam) or {}).items() if not k.startswith("_")})
    return out


def _in(r, h, s, v) -> bool:
    return r[0] <= h <= r[1] and r[2] <= s <= r[3] and r[4] <= v <= r[5]


def _hue_dist(a: float, b: float) -> float:
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


def classify_hsv(h: float, s: float, v: float, table: dict, cam: Optional[str] = None) -> Optional[str]:
    """The colour whose range holds (h, s, v), or None.  If two ranges hold it (they should not after a
    teach), the one whose hue centre is nearest wins.  `table` may be the colours_buildloop dict or a plain
    {colour: ranges}."""
    best = None
    for name, rs in ranges_for(table, cam).items():
        for r in rs:
            if _in(r, h, s, v):
                d = _hue_dist(h, (r[0] + r[1]) / 2.0)
                if best is None or d < best[0]:
                    best = (d, name)
    return None if best is None else best[1]


def masks(img, table: dict, cam: Optional[str] = None, on: Optional[Iterable[str]] = None) -> Dict[str, np.ndarray]:
    """One cleaned mask per colour (realcam.find.brick_masks with this camera's ranges)."""
    from realcam.find import brick_masks
    rs = ranges_for(table, cam)
    names = list(on) if on is not None else list(table.get("on") or rs)
    return brick_masks(img, rs, names)


def classify_region(img, mask, table: dict, cam: Optional[str] = None) -> tuple:
    """(colour, share of the region's pixels in that colour) for the pixels where mask > 0."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    px = hsv[mask > 0]
    if len(px) == 0:
        return None, 0.0
    best = (None, 0.0)
    for name, rs in ranges_for(table, cam).items():
        ok = np.zeros(len(px), bool)
        for r in rs:
            ok |= ((px[:, 0] >= r[0]) & (px[:, 0] <= r[1]) & (px[:, 1] >= r[2]) & (px[:, 1] <= r[3]) &
                   (px[:, 2] >= r[4]) & (px[:, 2] <= r[5]))
        share = float(ok.mean())
        if share > best[1]:
            best = (name, share)
    return best


# ------------------------------------------------------------------ sampling a brick's top face
def top_polygon_px(cam: dict, sheet_xy, sheet_yaw: float, L: float, W: float, top_above_sheet: float,
                   shrink: float = 0.6) -> np.ndarray:
    """Pixel polygon of the middle `shrink` part of a top face (sheet frame pose, top mm above the sheet)."""
    from realcam.geometry import project
    a = math.radians(sheet_yaw)
    c, s = math.cos(a), math.sin(a)
    hl, hw = L * shrink / 2.0, W * shrink / 2.0
    sq = np.array([[-hl, -hw], [hl, -hw], [hl, hw], [-hl, hw]])
    xy = sq @ np.array([[c, s], [-s, c]]) + np.asarray(sheet_xy, float)
    P = np.c_[xy, np.full(4, -float(top_above_sheet))]
    return project(P, cam["K"], cam["dist"], cam["R"], cam["t"])


def sample_top(img, cam: dict, sheet_xy, sheet_yaw: float, L: float, W: float, top_above_sheet: float,
               shrink: float = 0.6) -> np.ndarray:
    """HSV pixels (N x 3, uint8) of the middle of one top face in one picture."""
    poly = top_polygon_px(cam, sheet_xy, sheet_yaw, L, W, top_above_sheet, shrink)
    m = np.zeros(img.shape[:2], np.uint8)
    cv2.fillConvexPoly(m, np.round(poly).astype(np.int32), 255)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    return hsv[m > 0]


def _stats(px: np.ndarray) -> dict:
    px = np.asarray(px, float)
    q = lambda col: [round(float(np.percentile(px[:, col], p)), 1) for p in (2, 50, 98)]
    return {"h": q(0), "s": q(1), "v": q(2), "n": int(len(px))}


def _range_from(st: dict) -> list:
    """[h0, h1, s0, s1, v0, v1] round measured percentiles, with margins (more on S and V: light changes)."""
    h0, _, h1 = st["h"]
    s0, _, _ = st["s"]
    v0, _, v1 = st["v"]
    return [int(max(0, math.floor(h0) - 1)), int(min(180, math.ceil(h1) + 1)),
            int(max(0, s0 - 25)), 255, int(max(0, v0 - 35)), int(min(255, v1 + 35))]


def _split(ranges: Dict[str, list], stats: Dict[str, dict]) -> Dict[str, list]:
    """Make hue ranges of neighbouring colours not overlap: the boundary goes halfway between the nearer
    measured edges (2nd / 98th percentile), or between the medians if the measurements overlap."""
    out = {k: list(v) for k, v in ranges.items()}
    names = sorted(out, key=lambda k: stats[k]["h"][1])
    for a, b in zip(names, names[1:]):
        ra, rb = out[a], out[b]
        if ra[1] < rb[0]:
            continue
        sa, sb = stats[a]["h"], stats[b]["h"]
        cut = (sa[2] + sb[0]) / 2.0 if sa[2] < sb[0] else (sa[1] + sb[1]) / 2.0
        ra[1] = int(math.floor(cut))
        rb[0] = ra[1] + 1
    return out


def build_table(samples: Dict[str, Dict[str, dict]], base: Optional[dict] = None) -> dict:
    """A colours_buildloop table from per-camera stats {cam: {colour: _stats}} (kept in the table as
    "samples", so teaching one colour later still keeps the other one apart)."""
    t = copy.deepcopy(base or DEFAULT_TABLE)
    per_cam, pooled = {}, {}
    for cam, cols in samples.items():
        rs = {c: _range_from(st) for c, st in cols.items()}
        per_cam[cam] = {c: [r] for c, r in _split(rs, cols).items()}
        for c, st in cols.items():
            pooled.setdefault(c, []).append(st)
    shared, pst = {}, {}
    for c, sts in pooled.items():
        st = {"h": [min(s["h"][0] for s in sts), float(np.median([s["h"][1] for s in sts])), max(s["h"][2] for s in sts)],
              "s": [min(s["s"][0] for s in sts), float(np.median([s["s"][1] for s in sts])), max(s["s"][2] for s in sts)],
              "v": [min(s["v"][0] for s in sts), float(np.median([s["v"][1] for s in sts])), max(s["v"][2] for s in sts)],
              "n": sum(s["n"] for s in sts)}
        pst[c] = st
        shared[c] = _range_from(st)
    shared = _split(shared, pst) if shared else {}
    colours = dict(t.get("colours") or {})
    colours.update({c: [r] for c, r in shared.items()})
    t["colours"] = colours
    t["per_cam"] = per_cam
    t["samples"] = samples
    on = list(t.get("on") or [])
    t["on"] = on + [c for c in shared if c not in on]
    return t


def _s2r_of(scene, s2r):
    from realcam.calib import Sheet2Robot
    from realcam import paths
    if s2r is not None:
        return s2r if isinstance(s2r, Sheet2Robot) else Sheet2Robot(s2r)
    d = (getattr(scene, "health", {}) or {}).get("s2r") or paths.load("sheet2robot.json")
    if d is None:
        raise RuntimeError("no sheet2robot.json: cannot place the bricks in the pictures")
    return Sheet2Robot(d)


def teach(frames: Dict[str, np.ndarray], cams: Dict[str, dict], scene, labels: Dict[str, str], s2r=None,
          cfg: Optional[dict] = None, path: Optional[str] = None, write: bool = True, shrink: float = 0.6,
          min_px: int = 150) -> dict:
    """Measure each labelled brick's top face in each camera and return the new colours_buildloop table.

    frames {"A": img, "B": img}; cams {"A": {"K", "dist", "R", "t"}} (realcam.cameras.cam_models); scene: a
    Scene whose bricks carry the ids in labels; labels {brick id: colour name}.  write=True saves the table
    into bricks.json (path, default the one realcam reads) under "colours_buildloop", after a backup copy.
    Colours not labelled this time keep their earlier measurements."""
    from realcam.find import bricks_cfg
    full = cfg if cfg is not None else bricks_cfg()
    s2r = _s2r_of(scene, s2r)
    old = load_table(full)
    sheet_above = float((getattr(scene, "health", {}) or {}).get("sheet_above_pr21", 0.0))
    got: Dict[str, Dict[str, list]] = {}
    for b in scene.bricks:
        colour = labels.get(b.id)
        if not colour:
            continue
        k = full["kinds"].get(b.kind)
        if k is None:
            continue
        sx, sy = s2r.to_sheet(b.x, b.y)
        syaw = math.degrees(s2r.phi) - b.yaw
        top = b.top - sheet_above
        for cam, img in frames.items():
            if img is None or cam not in cams:
                continue
            px = sample_top(img, cams[cam], (sx, sy), syaw, float(k["L"]), float(k["W"]), top, shrink)
            if len(px) >= min_px:
                got.setdefault(cam, {}).setdefault(colour, []).append(px)
    if not got:
        raise RuntimeError("no labelled brick top was seen by any camera: nothing to teach")
    samples = copy.deepcopy(old.get("samples") or {})
    for cam, cols in got.items():
        for colour, pxs in cols.items():
            samples.setdefault(cam, {})[colour] = _stats(np.concatenate(pxs))
    table = build_table(samples, old)
    table["taught"] = time.strftime("%Y-%m-%d %H:%M:%S")
    table["_status"] = ("measured by buildloop.colour teach " + table["taught"] + " ("
                        + ", ".join(sorted({c for cols in samples.values() for c in cols})) + ")")
    if write:
        save_table(table, path)
    return table


def save_table(table: dict, path: Optional[str] = None) -> str:
    """Write the table into bricks.json under colours_buildloop (other keys untouched), backup first."""
    p = path or bricks_json_path()
    with open(p, encoding="utf-8") as f:
        full = json.load(f)
    shutil.copy2(p, p + ".bak_" + time.strftime("%Y%m%d_%H%M%S"))
    full[KEY] = table
    tmp = p + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(full, f, indent=1)
    os.replace(tmp, p)
    return p


def summary(table: dict) -> List[str]:
    lines = []
    for c, rs in ranges_for(table).items():
        lines.append(f"  {c:8s} " + "  ".join(f"H {r[0]}-{r[1]} S {r[2]}-{r[3]} V {r[4]}-{r[5]}" for r in rs))
    for cam, cols in (table.get("per_cam") or {}).items():
        for c, rs in cols.items():
            lines.append(f"  {c:8s} camera {cam}: " + "  ".join(f"H {r[0]}-{r[1]} S {r[2]}-{r[3]} V {r[4]}-{r[5]}" for r in rs))
    return lines


# ------------------------------------------------------------------ command line (wired by buildloop/__main__)
def teach_cli(argv: Optional[Sequence[str]] = None, frames_fn=None, models_fn=None, out=print, s2r=None) -> int:
    """teach COLOUR [--images A=..,B=..] [--labels id=colour,...] [--dry]

    Put bricks of ONE colour on the sheet (no cubes, no aluminium plate), then teach that colour; every
    coloured brick the cameras find is labelled COLOUR.  --labels names bricks one by one instead (ids as
    printed).  --dry shows the ranges without saving."""
    import argparse
    from realcam import paths
    from realcam.calib import Sheet2Robot
    ap = argparse.ArgumentParser(prog="python -m buildloop.colour teach", description=teach_cli.__doc__)
    ap.add_argument("colour", nargs="?", help="the colour of every brick on the sheet, e.g. yellow")
    ap.add_argument("--images", help="saved pictures instead of the cameras: A=path,B=path")
    ap.add_argument("--labels", help="id=colour,... (ids from the list printed first)")
    ap.add_argument("--dry", action="store_true", help="show the new ranges, do not save")
    a = ap.parse_args(list(argv or [])[1:] if argv and argv[0] == "teach" else list(argv or []))
    if not a.colour and not a.labels:
        out("say which colour is on the sheet, e.g.  python -m buildloop.colour teach yellow")
        return 2
    if s2r is None:
        d = paths.load("sheet2robot.json")
        if d is None:
            out("no realcam/sheet2robot.json: run  python -m realcam sheet2robot  first")
            return 2
        s2r = Sheet2Robot(d)
    elif not isinstance(s2r, Sheet2Robot):
        s2r = Sheet2Robot(s2r)
    if frames_fn is not None:
        frames = frames_fn()
    else:
        from realcam.cameras import frames_for
        frames = frames_for(["A", "B"], a.images)
    if models_fn is not None:
        cams = models_fn(frames)
    else:
        from realcam.cameras import cam_models
        cams = cam_models(frames)
    if not cams:
        out("no camera poses: run  python -m realcam locate")
        return 2
    from .scene import BASES, find_scene
    scene = find_scene(frames, cams, s2r, colours={"any": ANY}, on=["any"], bases=BASES)   # bricks lie on the sheet
    if not scene.bricks:
        out("no coloured brick found (are they on the sheet, in view of both cameras?)")
        return 1
    for b in scene.bricks:
        out(f"  {b.id:14s} {b.kind:7s} robot X {b.x:7.1f} Y {b.y:7.1f} yaw {b.yaw:6.1f} top {b.top:.1f}")
    if a.labels:
        labels = dict(p.split("=", 1) for p in a.labels.split(","))
    else:
        labels = {b.id: a.colour for b in scene.bricks}
    table = teach(frames, cams, scene, labels, s2r=s2r, write=not a.dry)
    out("colour ranges (H 0-180, S and V 0-255):")
    for ln in summary(table):
        out(ln)
    out("not saved (--dry)" if a.dry else f"saved into {bricks_json_path()} under '{KEY}' (backup made)")
    return 0


if __name__ == "__main__":
    sys.exit(teach_cli(sys.argv[1:]))
