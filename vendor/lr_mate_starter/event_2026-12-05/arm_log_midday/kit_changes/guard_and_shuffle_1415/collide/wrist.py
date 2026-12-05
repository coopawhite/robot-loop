"""Wrist camera guard (agent WATCH, collide/SPEC.md s3): is what is under the cup what the plan expects, and is
anything getting close during a descend?

    wg = WristGuard()                                   # loads realcam/wrist_auto.json (or pass wrist_auto=dict)
    r = wg.check_below(frame, {"what": "brick", "colour": "yellow", "hover_h": 40, "held": False})
    if r["ok"]: ... descend ...; after a pick / place that went well: wg.learn(frame, expect)
    wg.looming(prev, frame)                             # two wrist frames ~0.1-0.2 s apart during a straight descend

Frames are the wrist camera's pictures AS THE KIT READS THEM (realcam.cameras.open_role: turned 180 degrees as
cams.json says).  In those the cup sits at the top centre (runs/realcam/index_0.jpg is the raw, upside-down frame:
the cup is at its bottom centre there).  If the camera's rotation changes, change cup_box_frac.

WHAT IT CAN HONESTLY DO
  * Webcams are not a safety device.  This only answers questions; it commands nothing and writes no register.
  * check_below (at hover, before a descend) looks at a "footprint" round the pixel where the target sits at hover.
    That pixel and the px-per-mm come from realcam/wrist_auto.json (taught by the pole cameras on 60 mm cubes: its
    "h" is the CUP height above the SHEET with the cube top at 60 mm), and are replaced by what learn() saw in good
    views of the same situation once there are two.
      brick / cube / tower_top: one "not bare sheet" blob filling the footprint, about one brick (128 x 64 mm) or
        cube (60 mm) top in size, near the expected pixel (offset in px and robot mm), nothing else big beside it.
        Colour is a soft check only: green vs yellow/khaki/orange is told apart; yellow vs khaki vs orange is not
        (their hue bands overlap, and FANUC yellow is close).  A white brick on the white sheet cannot be seen:
        "colour": "white" answers ok + unsure.
      bare_sheet: nothing but white sheet and its markers in the footprint (expect["surface"] = "plate" for the
        bare aluminium plate: then grey counts as background too, which is weaker: a khaki brick in poor light is
        close to the plate's colour).
  * Holding a brick: the held 128 x 64 brick hangs under the cup and hides almost everything straight under it.
    Only the ring round it can be judged.  For bare_sheet the ring must be clear; for tower_top the answer is
    ok + unsure (the pole cameras and the swept check must vouch).  The held brick's pixels come from learn() with
    held=True (pixels that stay the same over 4+ good holding views), else from the blob hanging off the cup.
  * looming (during a straight descend): dense optical flow between two frames.  For a pure descent every still
    thing flows straight away from one point (the focus of expansion), faster the closer it is.  It flags
    (a) a patch expanding much faster than the target (= much closer than the target: an unplanned tall thing),
    (b) a patch moving sideways or against the expansion (= moving on its own: a hand).  Patches that do not move
    in the picture are carried with the camera (cup, held brick) and are ignored.  It needs texture: a white thing
    over the white sheet gives no flow and is not seen.  It is not a range finder and cannot judge sideways moves.
"""
from __future__ import annotations

import math
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

DEFAULTS = {
    "work_w": 480,                          # working width for check_below (1920 / 4)
    "loom_w": 240,                          # working width for looming (1920 / 8)
    "cup_box_frac": [0.37, 0.0, 0.60, 0.31],  # x0, y0, x1, y1 of cup + plunger in the ROTATED picture (index_0.jpg)
    "self_grow": 0.6,                       # learnt self pixels only inside the cup box grown by this
    "f_px": 1400.0,                         # C920 estimate at 1920 wide
    "cam_above_tip_mm": None,               # None: from wrist_auto's J; else a measured number
    "fit_target_top_mm": 60.0,              # wrist_auto was taught on 60 mm cubes (its h = cup above the SHEET)
    "cup_base_mm": 71.0,
    "margin_mm": 15.0,                      # round the cup base (or the held brick) for the footprint
    "brick_mm": [128.0, 64.0],
    "cube_mm": 60.0,
    "marker_mm": 25.0,
    "max_offset_mm": 20.0,                  # target centre further than this from where it should be -> not ok
    "min_target_frac": 0.30,                # target must fill this much of the visible footprint
    "max_foreign_frac": 0.08,               # coloured pixels where none are expected
    "bare_max_mm2": 900.0,                  # a non-sheet blob bigger than this (30 x 30 mm) is "something there"
    "min_visible_frac": 0.30,               # less of the footprint visible than this -> cannot judge
    "held_margin_mm": 45.0,                 # holding: the ring this far round the held brick's footprint is checked
    "min_visible_frac_held": 0.15,          # holding: at least this much of that ring must show
    "area_lo": 0.35, "area_hi": 2.8,        # target blob area / expected top area (sides show in the oblique view)
    "held_blob_max_x": 1.6,                 # unlearnt held blob bigger than this x one held brick: something touches it
    "held_hidden_ok": True,                 # holding and cannot see: ok + unsure (pole cameras must vouch)
    "white_s": 60,                          # after white balance: sheet = S below this and V above white_v_frac * ref
    "white_v_frac": 0.62,
    "grey_s": 75, "dark_v": 60,
    "extra_colours": {                      # HSV ranges beside realcam.find's (H 0..180); soft checks only
        "yellow": [[18, 34, 90, 255, 90, 255]],
        "khaki": [[8, 30, 35, 160, 35, 215]],
    },
    "colour_family": {"yellow": "warm", "khaki": "warm", "tan": "warm", "orange": "warm", "red": "warm",
                      "green": "green", "blue": "blue", "white": "white"},
    "max_refs": 8,
    "loom_ratio": 1.7,                      # local expansion rate > this x the target's = closer than the target
    "loom_min_frac": 0.03,                  # flagged area must be at least this much of the picture
    "loom_tang_px": 1.0,                    # px at loom_w: sideways flow that a pure descent cannot make
    "loom_still_px": 0.35,                  # a patch moving less than this rides with the camera (tool, held brick)
    "loom_rate_floor": 0.004,               # expansion per frame pair below this = "not descending"
    "colours": None,                        # None: realcam colours.json or find.DEFAULT_COLOURS
}

ALIASES = {"tan": "khaki", "khaki_tall_2x4": "khaki", "yellow_2x4": "yellow"}


def _cfg(cfg):
    c = {k: (dict(v) if isinstance(v, dict) else v) for k, v in DEFAULTS.items()}
    for k, v in (cfg or {}).items():
        if isinstance(v, dict) and isinstance(c.get(k), dict):
            c[k].update(v)
        else:
            c[k] = v
    return c


def _load_colours(c):
    if c.get("colours"):
        return c["colours"]
    from realcam.find import DEFAULT_COLOURS
    try:
        from realcam import paths
        return paths.load("colours.json") or DEFAULT_COLOURS
    except Exception:                       # noqa: BLE001
        return DEFAULT_COLOURS


def _norm_colour(col):
    if not col:
        return None
    col = str(col).lower()
    return ALIASES.get(col, col)


class WristGuard:
    def __init__(self, cfg=None, wrist_auto: Optional[dict] = None):
        self.c = _cfg(cfg)
        if wrist_auto is None:
            try:
                from realcam import paths
                wrist_auto = paths.load("wrist_auto.json") or {}
            except Exception:               # noqa: BLE001
                wrist_auto = {}
        self.wa = wrist_auto or {}
        self.fits = {float(k): v for k, v in (self.wa.get("fits") or {}).items()}
        self.colours = _load_colours(self.c)
        self.cam_above = self._cam_above()
        self.refs: Dict[tuple, List[dict]] = {}
        self.thumbs: Dict[object, List[np.ndarray]] = {}          # per held key (None = not holding)
        self.self_learnt: Dict[object, np.ndarray] = {}           # bool at 80 x 45, per held key
        self.last_ms = None
        self.last_loom_ms = None

    # ---------------------------------------------------------------- geometry
    def _cam_above(self) -> float:
        """Camera height above the cup tip along the view (mm), from the taught Jacobian's scale."""
        if self.c["cam_above_tip_mm"] is not None:
            return float(self.c["cam_above_tip_mm"])
        for h, f in sorted(self.fits.items()):
            J = np.asarray(f["J"], float)
            s = math.sqrt(abs(np.linalg.det(J)))
            if s > 0.5:
                above_top = float(f.get("h", h)) - float(self.c["fit_target_top_mm"])
                return float(min(400.0, max(120.0, self.c["f_px"] / s - above_top)))
        return 220.0

    def scale(self, hover_h: float, W: int = 1920) -> float:
        """px per mm at a surface hover_h mm below the cup tip, for an image W wide."""
        return self.c["f_px"] * W / 1920.0 / max(30.0, float(hover_h) + self.cam_above)

    def _fit_hover(self, f, hk) -> float:
        return float(f.get("h", hk)) - float(self.c["fit_target_top_mm"])

    def expected_px(self, hover_h: float, W: int = 1920, H: int = 1080, expect: Optional[dict] = None
                    ) -> Tuple[np.ndarray, Optional[dict], float, str]:
        """(pixel where the target centre should be, the fit used, extra tolerance px, source), full res W x H."""
        if expect is not None:
            refs = [r for r in self.refs.get(self._key(expect), []) if r.get("centre_px") is not None]
            if len(refs) >= 2:
                u = np.median(np.array([r["centre_px"] for r in refs], float), axis=0) * (W / 1920.0)
                fit = self._nearest_fit(hover_h)[1]
                return u, fit, 0.0, f"learnt ({len(refs)} good views)"
        hk, f = self._nearest_fit(hover_h)
        if f is not None:
            u = np.asarray(f["u_ref"], float) * (W / 1920.0)
            dh = abs(self._fit_hover(f, hk) - float(hover_h))
            return u, f, dh * 1.5 * W / 1920.0, "wrist_auto.json"
        return np.array([W / 2.0, H / 2.0]), None, 0.08 * W, "picture centre (nothing taught yet)"

    def _nearest_fit(self, hover_h):
        if not self.fits:
            return None, None
        hk = min(self.fits, key=lambda k: abs(self._fit_hover(self.fits[k], k) - float(hover_h)))
        return hk, self.fits[hk]

    def _box(self, shape, frac, grow=0.0) -> np.ndarray:
        H, W = shape[:2]
        x0, y0, x1, y1 = frac
        gx, gy = (x1 - x0) * grow, (y1 - y0) * grow
        m = np.zeros((H, W), bool)
        m[max(0, int((y0 - gy) * H)):int(math.ceil(min(1.0, y1 + gy) * H)),
          max(0, int((x0 - gx) * W)):int(math.ceil(min(1.0, x1 + gx) * W))] = True
        return m

    def cup_mask(self, shape, held_key=None) -> np.ndarray:
        """bool mask of the tool's own pixels (default box + learnt) at this image size."""
        H, W = shape[:2]
        m = self._box(shape, self.c["cup_box_frac"])
        for k in {None, held_key}:
            sl = self.self_learnt.get(k)
            if sl is not None:
                m |= cv2.resize(sl.astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST) > 0
        return m

    # ---------------------------------------------------------------- pixel classes
    def colour_masks(self, small) -> Dict[str, np.ndarray]:
        from realcam.find import colour_masks
        out = {k: v > 0 for k, v in colour_masks(small, self.colours).items()}
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        for name, ranges in (self.c.get("extra_colours") or {}).items():
            m = np.zeros(hsv.shape[:2], np.uint8)
            for r in ranges:
                m |= cv2.inRange(hsv, np.array([r[0], r[2], r[4]], np.uint8), np.array([r[1], r[3], r[5]], np.uint8))
            out[name] = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
        return out

    def classes(self, small, surface: str = "sheet") -> Dict[str, object]:
        """Background (white sheet; grey too on the plate), dark, coloured, and the colour masks."""
        cm = self.colour_masks(small)
        f = small.astype(np.float32)
        V0 = f.max(axis=2)
        br = V0 >= np.percentile(V0, 75)                # white balance on the brightest quarter (mostly sheet)
        ref = np.median(f[br], axis=0) if br.sum() > 50 else np.full(3, 200.0)
        wb = np.clip(f * (ref.mean() / np.maximum(ref, 1.0))[None, None, :], 0, 255).astype(np.uint8)
        hsv = cv2.cvtColor(wb, cv2.COLOR_BGR2HSV)
        S, V = hsv[..., 1], hsv[..., 2]
        vref = float(np.percentile(V, 90))
        white = (S < self.c["white_s"]) & (V >= self.c["white_v_frac"] * vref)
        dark = V <= self.c["dark_v"]
        coloured = (S >= self.c["grey_s"]) & ~dark
        bg = white.copy()
        if surface == "plate":
            bg |= (S < self.c["grey_s"]) & ~dark
        nonbg = ~bg
        nonbg = cv2.morphologyEx(nonbg.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
        return {"colour": cm, "white": white, "dark": dark, "coloured": coloured, "nonbg": nonbg}

    def _components(self, nonbg, keep_out, s_px_mm) -> List[dict]:
        """Non-background blobs (outside keep_out), with a marker-like flag."""
        m = (nonbg & ~keep_out).astype(np.uint8)
        n, lab, st, cen = cv2.connectedComponentsWithStats(m, connectivity=8)
        mk_side = self.c["marker_mm"] * s_px_mm
        out = []
        for i in range(1, n):
            a = float(st[i, cv2.CC_STAT_AREA])
            if a < 0.15 * mk_side * mk_side:
                continue
            w, h = float(st[i, cv2.CC_STAT_WIDTH]), float(st[i, cv2.CC_STAT_HEIGHT])
            marker = a <= 1.8 * mk_side * mk_side and max(w, h) <= 1.7 * mk_side
            out.append({"i": i, "area": a, "marker": marker, "lab": lab})
        return out

    def _held_mask(self, small, cls, s_held, held_key) -> Tuple[np.ndarray, str]:
        """Pixels of the held brick: learnt, else the blob hanging off the bottom of the cup box."""
        H, W = small.shape[:2]
        sl = self.self_learnt.get(held_key)
        if sl is not None:
            m = cv2.resize(sl.astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST) > 0
            return cv2.dilate(m.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0, "learnt"
        x0, y0, x1, y1 = self.c["cup_box_frac"]
        seed = np.zeros((H, W), bool)
        seed[int(y1 * H):min(H, int(y1 * H) + max(3, H // 30)), int(x0 * W):int(math.ceil(x1 * W))] = True
        n, lab = cv2.connectedComponents(cls["nonbg"].astype(np.uint8))
        ids = set(np.unique(lab[seed & cls["nonbg"]])) - {0}
        out = np.isin(lab, list(ids)) if ids else np.zeros((H, W), bool)
        return cv2.dilate(out.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0, "blob under the cup"

    # ---------------------------------------------------------------- the check before a descend
    def check_below(self, frame, expect: dict) -> dict:
        """expect = {"what": "brick"|"cube"|"tower_top"|"bare_sheet", "colour": ..., "hover_h": mm above the target
        top, "held": bool, "held_colour": ..., "footprint_mm": [128, 64], "surface": "sheet"|"plate"}
        -> {"ok", "reason", "score", "offset_px", "offset_mm", "unsure", ...}.
        ok False = do not descend.  unsure True = could not really check (the pole cameras must vouch)."""
        t0 = time.perf_counter()
        try:
            return self._check(frame, expect)
        finally:
            self.last_ms = (time.perf_counter() - t0) * 1000.0

    def _expected_top_mm2(self, expect, what) -> float:
        if expect.get("footprint_mm"):
            l, w = (float(v) for v in expect["footprint_mm"][:2])
            return l * w
        if what == "cube" or expect.get("size_mm"):
            s = float(expect.get("size_mm", self.c["cube_mm"]))
            return s * s
        l, w = self.c["brick_mm"]
        return float(l) * float(w)

    def _check(self, frame, expect) -> dict:
        c = self.c
        what = str(expect.get("what", "brick"))
        colour = _norm_colour(expect.get("colour"))
        hover_h = float(expect.get("hover_h", 35.0))
        held = bool(expect.get("held", False))
        surface = expect.get("surface") or "sheet"
        res = {"ok": False, "reason": "", "score": 0.0, "offset_px": None, "offset_mm": None, "unsure": False,
               "what": what}
        if frame is None:
            res["reason"] = "no wrist picture"
            return res
        if what in ("brick", "cube") and held:
            res["reason"] = "the plan says pick, but the cup is already holding something"
            return res
        H0, W0 = frame.shape[:2]
        W = int(c["work_w"])
        sc = W / W0
        small = cv2.resize(frame, (W, int(round(H0 * sc))), interpolation=cv2.INTER_AREA)
        g = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        if float(g.mean()) < 18 or float(g.std()) < 6:
            res["reason"] = "wrist camera covered or dark"
            return res
        cls = self.classes(small, surface)
        held_key = (_norm_colour(expect.get("held_colour")), tuple(expect.get("footprint_mm") or ())) if held else None
        selfm = self.cup_mask(small.shape, held_key)
        s = self.scale(hover_h, W)                                    # px per mm at the target top, working size
        held_how = None
        if held:
            hm, held_how = self._held_mask(small, cls, self.scale(0.0, W), held_key)
            exp_held = self._expected_top_mm2(expect, "brick") * self.scale(0.0, W) ** 2
            res["held_mask"] = held_how
            res["held_blob_x"] = round(float(hm.sum()) / max(1.0, exp_held), 2)
            if held_how != "learnt" and hm.sum() > c["held_blob_max_x"] * exp_held:
                # the blob hanging off the cup is bigger than one held brick: something touches it in the picture
                # (or the held brick cannot be told apart).  Fail closed; learn() fixes the held mask over time.
                res["reason"] = ("something touches the held brick in the wrist picture (or the held brick cannot be "
                                 "told apart yet): not placing")
                return res
            selfm = selfm | hm
        u_full, fit, extra_tol, src = self.expected_px(hover_h, W0, H0, expect)
        u = u_full * sc
        if held:
            l, w = (expect.get("footprint_mm") or c["brick_mm"])[:2]
            R_mm = 0.5 * math.hypot(float(l), float(w)) + c["held_margin_mm"]
        else:
            R_mm = c["cup_base_mm"] / 2.0 + c["margin_mm"]
        R = s * R_mm
        yy, xx = np.mgrid[0:small.shape[0], 0:small.shape[1]]
        foot = (xx - u[0]) ** 2 + (yy - u[1]) ** 2 <= R * R
        n_foot = max(1, int(foot.sum()))
        vis = foot & ~selfm
        n_vis = int(vis.sum())
        vis_frac = n_vis / n_foot
        res.update(visible_frac=round(vis_frac, 3), expected_px=[round(float(v), 1) for v in u_full],
                   expected_src=src, footprint_r_px=round(R / sc, 1), px_per_mm=round(s / sc, 2))
        if vis_frac < (c["min_visible_frac_held"] if held else c["min_visible_frac"]):
            if held and c["held_hidden_ok"]:
                res.update(ok=True, unsure=True, reason=f"the held brick hides what is under the cup "
                                                        f"({vis_frac * 100:.0f} % visible): the pole cameras must vouch")
            else:
                res["reason"] = f"the tool hides what is under the cup ({vis_frac * 100:.0f} % visible)"
            return res
        comps = self._components(cls["nonbg"], selfm, s)
        lab = comps[0]["lab"] if comps else None
        big = []
        for cp in comps:
            ov = int(((lab == cp["i"]) & vis).sum())
            if ov > 0:
                big.append(dict(cp, ov=ov))
        coloured_f = float((cls["coloured"] & vis).sum()) / max(1, n_vis)
        res["coloured_frac"] = round(coloured_f, 3)
        bare_max_px = c["bare_max_mm2"] * s * s

        # ---- bare sheet (or ring round a held brick for a place on the sheet)
        if what in ("bare_sheet", "bare", "sheet", "bare_plate"):
            things = [b for b in big if not b["marker"] and b["ov"] > bare_max_px]
            problems = []
            if things:
                bb = max(things, key=lambda b: b["ov"])
                problems.append(f"something about {bb['ov'] / (s * s) / 100:.0f} cm2 is where the brick should go")
            if coloured_f > c["max_foreign_frac"]:
                seen = [k for k, v in cls["colour"].items() if float((v & vis).sum()) / max(1, n_vis) > 0.02]
                problems.append(f"a {'/'.join(seen) or 'coloured'} thing is where the brick should go")
            stats = {"foreign": max(coloured_f, max([b["ov"] for b in things], default=0) / max(1, n_vis))}
            problems += self._vs_refs(expect, stats)
            res["foreign_frac"] = round(stats["foreign"], 3)
            res["score"] = round(1.0 - min(1.0, stats["foreign"] / max(1e-6, c["max_foreign_frac"]) / 2), 3)
            res["ok"] = not problems
            res["reason"] = "; ".join(problems) if problems else (
                "clear round the held brick" if held else f"bare {surface} under the cup")
            if held:
                res["unsure"] = held_how == "not separated"
                if res["ok"] and res["unsure"]:
                    res["reason"] += " (could not tell the held brick apart: the pole cameras must vouch)"
            return res

        # ---- placing on a tower top while holding: only the ring shows, and the tower's sides look like "stuff"
        if held:
            res.update(ok=True, unsure=True, score=0.5,
                       reason="holding: the held brick hides the tower top; not checked by the wrist camera "
                              "(the pole cameras and the swept check must vouch)")
            return res

        # ---- brick / cube / tower top
        if colour == "white":
            res.update(ok=True, unsure=True, reason="a white brick on the white sheet cannot be seen by the wrist "
                                                    "camera: not checked (the pole cameras must vouch)")
            return res
        cands = [b for b in big if not b["marker"]]
        best = max(cands, key=lambda b: b["ov"]) if cands else None
        exp_a = self._expected_top_mm2(expect, what) * s * s
        res["segmented_by"] = "not sheet"
        if best is not None and best["area"] > c["area_hi"] * exp_a:
            # merged with the plate / floor behind it: try the saturated pixels alone (a coloured brick on grey)
            alt = [dict(b, ov=int(((b["lab"] == b["i"]) & vis).sum()))
                   for b in self._components(cls["coloured"], selfm, s) if not b["marker"]]
            alt = [b for b in alt if b["ov"] > 0]
            if alt:
                b2 = max(alt, key=lambda b: b["ov"])
                if b2["area"] <= c["area_hi"] * exp_a and b2["ov"] >= c["min_target_frac"] * n_vis:
                    lab = b2["lab"]
                    cands = alt
                    best = b2
                    res["segmented_by"] = "colour (the not-sheet blob ran into the background)"
        tgt_f = 0.0 if best is None else best["ov"] / max(1, n_vis)
        res["target_frac"] = round(tgt_f, 3)
        noun = {"cube": "cube", "tower_top": "tower top"}.get(what, "brick")
        if best is None or tgt_f < c["min_target_frac"]:
            res["reason"] = f"no {colour + ' ' if colour else ''}{noun} under the cup (only {tgt_f * 100:.0f} % of " \
                            "the spot under it is not bare sheet)"
            res["score"] = round(tgt_f, 3)
            return res
        bi = (lab == best["i"])
        bm = bi.astype(np.uint8)
        ys, xs = np.nonzero(bi)
        cxy = np.array([xs.mean(), ys.mean()])
        area = float(len(xs))
        Hs, Ws = small.shape[:2]
        touches_self = bool((cv2.dilate(bm, np.ones((5, 5), np.uint8)) > 0)[selfm].any())
        touches_edge = bool(xs.min() <= 1 or ys.min() <= 1 or xs.max() >= Ws - 2 or ys.max() >= Hs - 2)
        off_px = (cxy - u) / sc
        off_mm = self._px_to_mm(off_px, fit, s / sc)
        res.update(offset_px=[round(float(v), 1) for v in off_px], offset_mm=[round(v, 1) for v in off_mm],
                   target_area_x_top=round(area / exp_a, 2), centre_px=[round(float(v) / sc, 1) for v in cxy],
                   cut_off=touches_self or touches_edge)
        problems, notes = [], []
        tol_mm = c["max_offset_mm"] + extra_tol / max(1e-6, s / sc)
        if touches_self or touches_edge:
            tol_mm *= 2.0                                   # part of it is hidden: its centre is biased
        if math.hypot(*off_mm) > tol_mm:
            problems.append(f"the {noun} is {math.hypot(*off_mm):.0f} mm from where it should be")
        if area > c["area_hi"] * exp_a:
            problems.append(f"the thing under the cup is {area / exp_a:.1f} {noun} tops big (more than one, or not "
                            f"what was planned)")
        elif area < c["area_lo"] * exp_a and not (touches_self or touches_edge):
            problems.append(f"the thing under the cup is only {area / exp_a:.1f} of a {noun} top (not what was planned)")
        # colour: soft.  Only a different colour FAMILY is a problem (green vs yellow), never yellow vs khaki.
        cm = cls["colour"]
        fr = {k: float((v & bi).sum()) / max(1.0, area) for k, v in cm.items()}
        res["colour_fracs"] = {k: round(v, 2) for k, v in fr.items() if v > 0.02}
        fam = c["colour_family"]
        if colour:
            exp_f = fr.get(colour, 0.0)
            if colour in cm and exp_f < 0.2:
                other = [k for k, v in fr.items() if v >= 0.4 and fam.get(k, k) != fam.get(colour, colour)]
                if other:
                    problems.append(f"it looks {other[0]}, not {colour}")
                else:
                    notes.append(f"colour not confirmed ({colour} {exp_f * 100:.0f} %)")
            elif colour not in cm:
                notes.append(f"{colour}: colour not checked")
        others = [b for b in cands if b is not best and b["ov"] > bare_max_px]
        fore_f = sum(b["ov"] for b in others) / max(1, n_vis)
        res["foreign_frac"] = round(fore_f, 3)
        if others:
            problems.append(f"something else is under the cup too ({fore_f * 100:.0f} % of the spot)")
        problems += self._vs_refs(expect, {"area_x_top": area / exp_a, "foreign": fore_f})
        res["score"] = round(tgt_f * (1.0 - min(1.0, fore_f * 3)), 3)
        res["ok"] = not problems
        res["reason"] = "; ".join(problems) if problems else (
            f"{colour + ' ' if colour else ''}{noun} under the cup" + (f" ({'; '.join(notes)})" if notes else ""))
        return res

    def _px_to_mm(self, off_px, fit, s_full) -> List[float]:
        """Pixel offset (full res) -> mm (robot frame if the wrist fit's J is known, else picture axes)."""
        if fit is not None:
            try:
                d = np.linalg.solve(np.asarray(fit["J"], float), np.asarray(off_px, float))
                return [float(d[0]), float(d[1])]
            except np.linalg.LinAlgError:
                pass
        return [float(off_px[0] / s_full), float(off_px[1] / s_full)]

    # ---------------------------------------------------------------- learning
    @staticmethod
    def _key(expect) -> tuple:
        what = str(expect.get("what", "brick"))
        what = "bare_sheet" if what in ("bare", "sheet") else what
        return (what, _norm_colour(expect.get("colour")), bool(expect.get("held")),
                _norm_colour(expect.get("held_colour")), int(round(float(expect.get("hover_h", 35.0)) / 10.0)))

    def _vs_refs(self, expect, d) -> List[str]:
        refs = self.refs.get(self._key(expect)) or []
        if len(refs) < 2:
            return []
        out = []
        if "area_x_top" in d:
            a = [r["area_x_top"] for r in refs if r.get("area_x_top")]
            if a:
                a = float(np.median(a))
                if not (0.5 * a <= d["area_x_top"] <= 2.0 * a):
                    out.append(f"it looks {d['area_x_top'] / a:.1f}x the size it did in {len(refs)} earlier good views")
        fmax = max(r.get("foreign", 0.0) for r in refs)
        if d["foreign"] > fmax + self.c["max_foreign_frac"]:
            out.append(f"more is under the cup than in {len(refs)} earlier good views")
        return out

    def learn(self, frame, expect) -> None:
        """Keep a reference for this situation (call it only after a pick / place that went well) and learn which
        pixels are the tool's own (and the held brick's): they stay the same while everything else changes."""
        if frame is None:
            return
        r = self._check(frame, expect)
        held = bool(expect.get("held"))
        hk = (_norm_colour(expect.get("held_colour")), tuple(expect.get("footprint_mm") or ())) if held else None
        th = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (80, 45), interpolation=cv2.INTER_AREA)
        lst = self.thumbs.setdefault(hk, [])
        lst.append(th.astype(np.float32))
        del lst[:-12]
        if len(lst) >= 4:
            st = np.stack(lst).std(axis=0)
            if float(np.median(st)) > 8.0:                 # the scene really changed between the views
                still = st < 6.0
                zone = self._box((45, 80), self.c["cup_box_frac"], self.c["self_grow"])
                if held:                                   # the held brick hangs below the cup box
                    x0, _, x1, _ = self.c["cup_box_frac"]
                    zone |= self._box((45, 80), [max(0.0, x0 - 0.25), 0.0, min(1.0, x1 + 0.25), 0.9])
                n, labl = cv2.connectedComponents((still & zone).astype(np.uint8))
                cupz = self._box((45, 80), self.c["cup_box_frac"])
                ids = set(np.unique(labl[cupz & still])) - {0}
                self.self_learnt[hk] = np.isin(labl, list(ids)) if ids else (still & cupz)
        if not r["ok"] or r.get("unsure"):
            return
        ref = {"foreign": r.get("foreign_frac", 0.0), "t": time.time()}
        if "target_area_x_top" in r:
            ref["area_x_top"] = r["target_area_x_top"]
        if r.get("centre_px") is not None:            # biased if cut off by the cup, but the same bias as at check time
            W0 = frame.shape[1]
            ref["centre_px"] = [v * 1920.0 / W0 for v in r["centre_px"]]
        lst = self.refs.setdefault(self._key(expect), [])
        lst.append(ref)
        del lst[:-int(self.c["max_refs"])]

    # ---------------------------------------------------------------- looming during a descend
    def looming(self, prev, frame) -> dict:
        """Two wrist frames (prev earlier) during a straight descend -> {"ok", "reason", "score", ...}.
        ok False = something is much closer than the target, or moving on its own."""
        t0 = time.perf_counter()
        try:
            return self._looming(prev, frame)
        finally:
            self.last_loom_ms = (time.perf_counter() - t0) * 1000.0

    def _looming(self, prev, frame) -> dict:
        c = self.c
        out = {"ok": True, "reason": "", "score": 0.0}
        if prev is None or frame is None:
            return {"ok": True, "reason": "no frames to compare", "score": 0.0, "unsure": True}
        W = int(c["loom_w"])

        def prep(img):
            if img.shape[1] != W:
                img = cv2.resize(img, (W, int(round(img.shape[0] * W / img.shape[1]))), interpolation=cv2.INTER_AREA)
            return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img

        a, b = prep(prev), prep(frame)
        H = a.shape[0]
        ma, mb = float(a.mean()), float(b.mean())
        if mb < 0.45 * ma and float(b.std()) < 0.5 * float(a.std()):
            out.update(ok=False, reason="the view went dark all at once (something right in front of the camera)",
                       score=1.0)
            return out
        a = cv2.GaussianBlur(a, (3, 3), 0)
        b = cv2.GaussianBlur(b, (3, 3), 0)
        b = np.clip(b.astype(np.float32) * (ma / max(1.0, mb)), 0, 255).astype(np.uint8)   # exposure change
        flow = cv2.calcOpticalFlowFarneback(a, b, None, 0.5, 4, 15, 3, 5, 1.2, 0)
        selfm = self.cup_mask(a.shape)
        gx = cv2.Sobel(a, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(a, cv2.CV_32F, 0, 1, ksize=3)
        tex = cv2.boxFilter(cv2.magnitude(gx, gy), -1, (7, 7)) > 40.0
        mag = np.linalg.norm(flow, axis=2)
        valid = tex & ~selfm
        yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
        step = 3
        sel = (valid & (mag > c["loom_still_px"]))[::step, ::step]
        P = np.c_[xx[::step, ::step][sel], yy[::step, ::step][sel]]
        F = flow[::step, ::step][sel]
        if len(P) < 60:
            out.update(unsure=True, reason="too little texture (or no motion) in the wrist view to judge")
            return out
        # focus of expansion: the point every flow line passes through (least squares, robust)
        n = np.c_[-F[:, 1], F[:, 0]] / np.maximum(np.linalg.norm(F, axis=1, keepdims=True), 1e-6)
        keep = np.ones(len(P), bool)
        foe = np.array([W / 2.0, H / 2.0])
        for _ in range(4):
            A = n[keep]
            bb = (n[keep] * P[keep]).sum(1)
            wts = np.linalg.norm(F[keep], axis=1)
            try:
                foe = np.linalg.lstsq(A * wts[:, None], bb * wts, rcond=None)[0]
            except np.linalg.LinAlgError:
                break
            d = np.abs((n * (foe[None, :] - P)).sum(1))            # distance of the foe from each flow line
            thr = max(3.0, 2.5 * float(np.median(d[keep])))
            keep = d < thr
            if keep.sum() < 30:
                break
        if not np.all(np.isfinite(foe)) or np.abs(foe).max() > 4 * W:
            foe = np.array([W / 2.0, H / 2.0])
        dx, dy = xx - foe[0], yy - foe[1]
        dist = np.sqrt(dx * dx + dy * dy)
        ex, ey = dx / np.maximum(dist, 1e-3), dy / np.maximum(dist, 1e-3)
        fr = flow[..., 0] * ex + flow[..., 1] * ey                  # outward along the ray from the foe
        ft = -flow[..., 0] * ey + flow[..., 1] * ex                 # sideways
        rate = fr / np.maximum(dist, 1.0)
        far = dist > 15.0
        edge = max(4, W // 40)                                       # flow at the picture's edge is unreliable
        far[:edge, :] = far[-edge:, :] = False
        far[:, :edge] = far[:, -edge:] = False
        good = valid & far & (mag > c["loom_still_px"])
        glob = float(np.median(rate[good])) if good.sum() > 40 else 0.0
        descending = glob > c["loom_rate_floor"]
        u, _, _, _ = self.expected_px(35.0, W, H)
        tgt = ((xx - u[0]) ** 2 + (yy - u[1]) ** 2 <= (0.12 * W) ** 2) & good
        ref_rate = float(np.median(rate[tgt])) if tgt.sum() > 40 else float(np.percentile(rate[good], 75)) \
            if good.sum() > 40 else glob
        ref_rate = max(ref_rate, glob, c["loom_rate_floor"])
        bs = max(8, W // 16)
        flag = np.zeros((H, W), np.uint8)
        worst, why = 0.0, set()
        for y0 in range(0, H - bs + 1, bs // 2):
            for x0 in range(0, W - bs + 1, bs // 2):
                sl = (slice(y0, y0 + bs), slice(x0, x0 + bs))
                vb = valid[sl] & far[sl]
                if vb.sum() < 0.3 * bs * bs:
                    continue
                if float(np.median(mag[sl][vb])) < c["loom_still_px"]:
                    continue                                         # rides with the camera (tool / held brick)
                e = float(np.median(rate[sl][vb]))
                frm = float(np.median(fr[sl][vb]))
                tm = float(np.median(np.abs(ft[sl][vb])))
                ratio = e / ref_rate if descending else 0.0
                worst = max(worst, ratio)
                tang_thr = max(c["loom_tang_px"], 0.35 * abs(frm))
                if descending and ratio > c["loom_ratio"]:
                    flag[sl] = 1
                    why.add("closer")
                elif tm > tang_thr or (descending and frm < -c["loom_tang_px"]):
                    flag[sl] = 1
                    why.add("moving")
        n_c, lab_c, st_c, _ = cv2.connectedComponentsWithStats(flag, connectivity=8)
        if n_c > 1:                                                  # one patch must be big, not scattered blocks
            j = 1 + int(np.argmax(st_c[1:, cv2.CC_STAT_AREA]))
            flag = (lab_c == j).astype(np.uint8)
        ff = float(flag.sum()) / (W * H)
        k = 1920.0 / W
        out.update(descending=descending, expansion=round(glob, 4), ref_rate=round(ref_rate, 4),
                   foe_px=[round(float(v) * k, 0) for v in foe], flagged_frac=round(ff, 3), worst_ratio=round(worst, 2),
                   score=round(ff / c["loom_min_frac"], 2))
        if ff >= c["loom_min_frac"]:
            ys, xs = np.nonzero(flag)
            words = {"closer": "much closer than the target", "moving": "moving on its own"}
            out.update(ok=False, why=sorted(why),
                       bbox_px=[int(xs.min() * k), int(ys.min() * k), int((xs.max() - xs.min()) * k),
                                int((ys.max() - ys.min()) * k)],
                       reason=f"something in {ff * 100:.0f} % of the wrist view is "
                              + " or ".join(words[w] for w in sorted(why)))
        return out
