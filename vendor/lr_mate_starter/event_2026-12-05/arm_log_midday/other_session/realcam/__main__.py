"""python -m realcam <command>   (READ-ONLY: cameras, plus HTTP GET of the robot's position; never moves the arm)

  list [--assign A=1,B=2,wrist=0] [--res 1920x1080]   cameras that open; saves realcam/cams.json
  view [--snap] [--roles A,B,wrist]                   live windows (sheet markers, cubes, FPS); s save, f find on/off, q quit
  calib-intrinsics --cam A [--sheet | --chess 9x6 --square 25 --images "glob" | --live 15]
  locate [--images A=a.jpg,B=b.jpg]                   pole camera poses from the sheet -> realcam/poses.json
  sheet2robot [--ids 0,5,23,18] [--points f.json] [--fallback --under-id 14 --sheet-x-dir +Y --plate-z Z]
  tune [--cam A | --image f.jpg] [--sample X,Y,R --colour red]   HSV ranges -> realcam/colours.json
  find [--set original|large] [--images A=..,B=..] [--pr21-z Z]  cubes in sheet mm and robot mm
  wrist-mark --colour red | wrist-scale --colour red | wrist-centre --colour red
  plan [--hover 50] [--pick] [--find find.json]       write a realarm PLAN FILE from the last find (realcam never runs it)
  record [--rate 10] [--size 960x540] [--still-every 5] [--auto-r10] [--lerobot]   footage + robot pose (read-only)
  record --scenes                                     static scenes: synced stills + find labels
  export <rec folder> [--fallback]                    raw session -> LeRobot dataset (il.vla_dataset) or fallback
  review <folder>                                     contact sheet(s)
  selftest                                            synthetic images, no hardware: locate + find error
  bricks find [--images A=..,B=..] [--white] [--kinds D2,D7]      toy bricks (realcam/bricks.json): kind, robot X Y
                                                      yaw, top height; READ-ONLY like find
  bricks plan rotate|move|stack|tower|build ...       a realarm PLAN FILE (realarm/brickplan.py; validated, never run)
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys
import time

import cv2
import numpy as np

from . import paths
from .calib import TOUCH_IDS, Sheet2Robot, fallback_from_pr21, fit_sheet2robot, wrist_offset, wrist_scale
from .cameras import (ROLES, cam_models, cams_cfg, frames_for, grab, gui_ok, intrinsics_for, open_cam, open_role)
from .find import COLOUR_ORDER, DEFAULT_COLOURS, annotate, blobs, colour_masks, find_cubes, find_in_camera, sizes_for
from .geometry import c920_estimate
from .robotlink import RobotReader
from .sheet import detect_markers, draw_markers, locate_camera, marker_centre

HOST = "192.168.1.10"
NO_GUI = ("OpenCV has no window support here (opencv-python-headless). Run scripts\\realcam_setup.bat once "
          "(swaps in opencv-python), or use --snap / --images.")


def _res(s):
    w, h = s.lower().split("x")
    return int(w), int(h)


def _colours():
    return paths.load("colours.json") or DEFAULT_COLOURS


def _save_img(folder, name, img):
    p = os.path.join(folder, name)
    cv2.imwrite(p, img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    return p


# ------------------------------------------------------------------ list
def cmd_list(a):
    found = []
    out = os.path.join(paths.runs_dir(), f"list_{paths.stamp()}")
    os.makedirs(out, exist_ok=True)
    for i in range(a.max):
        cap, info = open_cam(i, _res(a.res), focus=None)
        if cap is None:
            continue
        f = grab(cap, 3)
        cap.release()
        p = _save_img(out, f"index{i}.jpg", f) if f is not None else "-"
        n = len(detect_markers(f)) if f is not None else 0
        print(f"  index {i}: {info['size'][0]}x{info['size'][1]} {info.get('fourcc', '?')}  sheet markers seen {n:2d}  -> {p}")
        found.append(i)
    if not found:
        print("no camera opened (USB? another program using them? try fewer cameras / one USB port each)")
        return 1
    print(f"frames saved in {out}  (open them to see which index is which camera)")
    cfg = cams_cfg()
    if a.assign:
        pairs = dict(p.split("=") for p in a.assign.split(","))
    else:
        pairs = {}
        for r in ROLES:
            cur = cfg.get(r, {}).get("index")
            v = input(f"index for {'pole ' if r != 'wrist' else ''}{r} [{'' if cur is None else cur}] (Enter keeps, - clears): ").strip()
            if v == "-":
                cfg.pop(r, None)
            elif v:
                pairs[r] = v
    for r, v in pairs.items():
        if r not in ROLES:
            raise SystemExit(f"role must be one of {ROLES}")
        cfg[r] = {**cfg.get(r, {}), "index": int(v), "res": list(_res(a.res)), "mjpg": True,
                  "focus": cfg.get(r, {}).get("focus", 0.0), "exposure": cfg.get(r, {}).get("exposure"),
                  "wb": cfg.get(r, {}).get("wb"), "rotate": cfg.get(r, {}).get("rotate", 0)}
    print("saved", paths.save("cams.json", cfg))
    print(json.dumps(cfg, indent=1))
    return 0


# ------------------------------------------------------------------ view
def cmd_view(a):
    roles = [r for r in a.roles.split(",") if r in cams_cfg()]
    if not roles:
        raise SystemExit("no cameras assigned: python -m realcam list")
    caps = {}
    for r in roles:
        try:
            caps[r], info = open_role(r)
            print(f"  {r}: index {info['index']} {info['size']} {info.get('fourcc')} {', '.join(info.get('notes', []))}")
        except SystemExit as e:
            print(" ", e)
    if not caps:
        return 1
    out = paths.runs_dir()
    if a.snap or not gui_ok():
        if not a.snap:
            print(NO_GUI)
        st = paths.stamp()
        for r, c in caps.items():
            f = grab(c, 5)
            print(f"  {r}: {len(detect_markers(f))} sheet markers  -> {_save_img(out, f'snap_{st}_{r}.jpg', f)}")
            c.release()
        return 0
    sets, colours = paths.cube_sets(), _colours()
    sizes = sizes_for(sets, a.set)
    find_on, last_find, dets = True, 0.0, {}
    t_prev = time.time()
    fps = 0.0
    print("keys: s = save frames, f = cube finding on/off, q = quit")
    while True:
        frames = {r: grab(c, 0) for r, c in caps.items()}
        now = time.time()
        fps = 0.9 * fps + 0.1 / max(1e-3, now - t_prev)
        t_prev = now
        models = {}
        try:
            models = cam_models({r: f for r, f in frames.items() if f is not None and r != "wrist"})
        except SystemExit as e:
            if find_on:
                print(e, "(cube finding off)")
            find_on = False
        if find_on and models and now - last_find > 1.5:
            for r, m in models.items():
                dets[r] = find_in_camera(frames[r], m["K"], m["dist"], m["R"], m["t"], sizes, colours, cam=r)
            last_find = time.time()
        for r, f in frames.items():
            if f is None:
                continue
            show = f.copy()
            mk = detect_markers(f)
            draw_markers(show, mk)
            if r == "wrist":
                for name, mask in colour_masks(f, colours).items():
                    for c in blobs(mask, 300)[:3]:
                        cv2.drawContours(show, [c], -1, (255, 255, 255), 2)
                        x, y, _, _ = cv2.boundingRect(c)
                        cv2.putText(show, name, (x, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                wm = paths.load("wrist.json") or {}
                if "mark_px" in wm:
                    u, v = map(int, wm["mark_px"])
                    cv2.drawMarker(show, (u, v), (0, 255, 255), cv2.MARKER_CROSS, 40, 2)
            elif find_on:
                annotate(show, dets.get(r, []))
            cv2.putText(show, f"{r}  {len(mk)} markers  {fps:4.1f} fps  find {'on' if find_on else 'off'}",
                        (10, show.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
            sc = 960.0 / show.shape[1]
            cv2.imshow(f"realcam {r}", cv2.resize(show, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA))
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord("f"):
            find_on = not find_on
        if k == ord("s"):
            st = paths.stamp()
            for r, f in frames.items():
                if f is not None:
                    print("saved", _save_img(out, f"view_{st}_{r}.jpg", f))
    for c in caps.values():
        c.release()
    cv2.destroyAllWindows()
    return 0


# ------------------------------------------------------------------ intrinsics
def _sheet_views(imgs):
    obj, imp = [], []
    from .sheet import marker_corners3d
    for f in imgs:
        mk = detect_markers(f)
        if len(mk) < 6:
            continue
        ids = sorted(mk)
        obj.append(np.concatenate([marker_corners3d(k) for k in ids]).astype(np.float32))
        imp.append(np.concatenate([mk[k] for k in ids]).astype(np.float32))
    return obj, imp


def cmd_intrinsics(a):
    allc = paths.load("intrinsics.json", {}) or {}
    if a.images:
        imgs = [cv2.imread(p) for p in sorted(glob.glob(a.images))]
        imgs = [i for i in imgs if i is not None]
    elif a.live:
        cap, _ = open_role(a.cam)
        imgs = []
        for i in range(a.live):
            print(f"  frame {i + 1}/{a.live}: move the board/sheet to a new angle ...")
            time.sleep(2.0)
            imgs.append(grab(cap, 3))
        cap.release()
    elif a.sheet or a.chess:
        imgs = list(frames_for([a.cam]).values())
    else:
        imgs = []
    if not imgs:
        f = frames_for([a.cam]).get(a.cam) if a.cam in cams_cfg() else None
        w, h = (f.shape[1], f.shape[0]) if f is not None else (1920, 1080)
        allc[a.cam] = c920_estimate(w, h)
        print(f"{a.cam}: C920 ESTIMATE fx = fy = {allc[a.cam]['K'][0][0]:.0f} px, centre, no distortion ({w}x{h})")
        print("saved", paths.save("intrinsics.json", allc))
        return 0
    h, w = imgs[0].shape[:2]
    K0 = np.array((allc.get(a.cam) or c920_estimate(w, h))["K"], float)
    if a.chess:
        cols, rows = map(int, a.chess.lower().split("x"))
        objp = np.zeros((cols * rows, 3), np.float32)
        objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * a.square
        obj, imp = [], []
        for f in imgs:
            g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
            ok, c = cv2.findChessboardCorners(g, (cols, rows))
            if ok:
                c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1), (3, 30, 1e-3))
                obj.append(objp)
                imp.append(c)
        flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST
        src = "chessboard"
    else:
        obj, imp = _sheet_views(imgs)
        flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_ZERO_TANGENT_DIST
        if len(obj) < 3:      # one fixed view: only the focal length is identifiable
            flags |= cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3
        else:
            flags |= cv2.CALIB_FIX_K3
        src = "sheet"
    if not obj:
        raise SystemExit("no usable views (sheet: >= 6 markers; chessboard: whole board visible)")
    rms, K, d, _, _ = cv2.calibrateCamera(obj, imp, (w, h), K0.copy(), np.zeros(5), flags=flags)
    allc[a.cam] = {"K": K.tolist(), "dist": d.reshape(-1).tolist(), "size": [w, h],
                   "source": f"{src} ({len(obj)} views, rms {rms:.2f} px)"}
    print(f"{a.cam}: fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f} dist {np.round(d.reshape(-1), 4).tolist()}"
          f"  rms {rms:.3f} px from {len(obj)} views")
    if not 1100 < K[0, 0] * 1920.0 / w < 1750:
        print("WARNING: focal length far from a C920's (~1400 px at 1920): check the views; keep the ESTIMATE if unsure")
    print("saved", paths.save("intrinsics.json", allc), " -> now re-run: python -m realcam locate")
    return 0


# ------------------------------------------------------------------ locate
def cmd_locate(a):
    roles = a.roles.split(",")
    frames = frames_for(roles, a.images)
    poses = paths.load("poses.json", {}) or {}
    out = os.path.join(paths.runs_dir(), f"locate_{paths.stamp()}")
    os.makedirs(out, exist_ok=True)
    bad = 0
    for r, f in frames.items():
        h, w = f.shape[:2]
        K, d, src = intrinsics_for(r, w, h)
        mk = detect_markers(f)
        _save_img(out, f"{r}_raw.jpg", f)
        try:
            p = locate_camera(mk, K, d, a.min)
        except ValueError as e:
            print(f"  {r}: FAILED - {e}")
            _save_img(out, f"{r}_annotated.jpg", draw_markers(f.copy(), mk))
            bad += 1
            continue
        p.update({"size": [w, h], "K": K.tolist(), "dist": d.tolist(), "intrinsics": src, "time": paths.stamp()})
        poses[r] = p
        _save_img(out, f"{r}_annotated.jpg", draw_markers(f.copy(), mk, p, K, d))
        ok = "OK" if p["rms_px"] < 1.5 else "CHECK (rms > 1.5 px)"
        print(f"  {r}: {p['n_markers']} markers, reprojection {p['rms_px']:.2f} px (~{p['rms_mm_est']:.2f} mm), "
              f"camera {p['height_above_sheet_mm']:.0f} mm above the sheet, looking {p['look_down_deg']:.0f} deg down, "
              f"{p['dist_to_sheet_centre_mm']:.0f} mm from the sheet centre  [{ok}; intrinsics {src}]")
        worst = sorted(p["per_marker_rms_px"].items(), key=lambda kv: -kv[1])[:3]
        print(f"      worst markers (id: px): {worst}")
    if len(poses) >= 1:
        print("saved", paths.save("poses.json", poses))
    print(f"images in {out}")
    return 1 if bad else 0


# ------------------------------------------------------------------ sheet -> robot
def _read_xyz(reader, prompt):
    while True:
        v = input(prompt).strip()
        if v.lower() in ("skip", "s"):
            return None
        if v:
            try:
                xs = [float(x) for x in v.replace(",", " ").split()]
                if len(xs) == 3:
                    return xs
            except ValueError:
                pass
            print("    type X Y Z (three numbers), or 'skip', or just Enter to read the robot")
            continue
        try:
            p = reader.curpos()
            print(f"    read from the robot: X {p[0]:.2f}  Y {p[1]:.2f}  Z {p[2]:.2f}")
            return p[:3]
        except Exception as e:
            print(f"    could not read /KCL/show curpos ({e}); type X Y Z from the pendant instead")


def cmd_sheet2robot(a):
    reader = RobotReader(a.host, timeout=2.0)
    pr21 = None
    if a.pr21:
        pr21 = [float(v) for v in a.pr21.split(",")]
    else:
        try:
            txt = reader._get("/MD/POSREG.VA")
            from .robotlink import parse_pr
            pr21 = parse_pr(txt, 21)
            keep = os.path.join(paths.runs_dir(), "POSREG.VA")
            with open(keep, "w", encoding="latin-1") as fh:
                fh.write(txt)
            print(f"PR[21] read from the robot: {pr21}  (page saved as {keep}: python -m realarm read-pr21 --file {keep})")
        except Exception as e:
            print(f"PR[21] not readable ({e}); give --pr21 X,Y,Z later if find needs heights")
    if a.fallback:
        if pr21 is None:
            raise SystemExit("the fallback needs PR[21]: --pr21 X,Y,Z")
        plate = a.plate_z if a.plate_z is not None else pr21[2]
        d = fallback_from_pr21(pr21, a.under_id, a.sheet_x_dir, plate)
    elif a.points:
        pts = json.load(open(a.points))
        d = fit_sheet2robot([marker_centre(int(p["id"])) for p in pts], [[p["x"], p["y"], p["z"]] for p in pts], pr21)
        d["ids"] = [int(p["id"]) for p in pts]
    else:
        ids = [int(v) for v in a.ids.split(",")]
        print("YOU jog the arm (T1, deadman held, slow).  This program only READS the position.")
        print("For each marker: bring the cup tip down to just kiss the paper at the marker's CENTRE, then press Enter.")
        S, Q, used = [], [], []
        for i, k in enumerate(ids):
            v = _read_xyz(reader, f"  [{i + 1}/{len(ids)}] marker {k} at sheet {marker_centre(k)} mm: Enter = read robot, "
                                  "or type X Y Z, or 'skip': ")
            if v is None:
                continue
            S.append(marker_centre(k))
            Q.append(v)
            used.append(k)
        d = fit_sheet2robot(S, Q, pr21)
        d["ids"] = used
        d["touched"] = [[float(x) for x in q] for q in Q]
    d["time"] = paths.stamp()
    s2r = Sheet2Robot(d)
    print(f"sheet -> robot: rotation {d['phi_deg']:.2f} deg (sheet y mirrored), offset {d['t']}, plate Z {d['plate_z']:.2f}")
    if "residuals_mm" in d:
        print(f"residuals mm {d['residuals_mm']}  rms {d['rms_mm']}  max {d['max_mm']}  "
              f"scale {d.get('scale_robot_over_sheet')}  tilt {d.get('tilt_mm_per_100mm')} mm/100mm")
    for corner, (sx, sy) in (("sheet centre", (210.0, 148.5)), ("marker 0", marker_centre(0)), ("marker 23", marker_centre(23))):
        X, Y = s2r.to_robot(sx, sy)
        print(f"  {corner:12s} -> robot X {X:7.1f}  Y {Y:7.1f}")
    for w in d.get("warnings", []):
        print("WARNING:", w)
    print("saved", paths.save("sheet2robot.json", d))
    return 0


# ------------------------------------------------------------------ tune
def cmd_tune(a):
    if a.image:
        img = cv2.imread(a.image)
    else:
        img = frames_for([a.cam])[a.cam]
    cols = json.loads(json.dumps(_colours()))
    if a.sample:
        x, y, r = (int(v) for v in a.sample.split(","))
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)[max(0, y - r):y + r, max(0, x - r):x + r].reshape(-1, 3)
        h, s, v = hsv[:, 0].astype(int), hsv[:, 1], hsv[:, 2]
        print(f"HSV at ({x},{y}) r {r}: H {np.percentile(h, [5, 50, 95])}  S {np.percentile(s, [5, 50, 95])}  V {np.percentile(v, [5, 50, 95])}")
        if a.colour:
            smin, vmin = int(max(40, np.percentile(s, 2) - 30)), int(max(25, np.percentile(v, 2) - 40))
            if a.colour == "red":
                hh = np.where(h > 90, h - 180, h)
                lo, hi = int(np.percentile(hh, 2) - 4), int(np.percentile(hh, 98) + 4)
                cols["red"] = [[max(0, lo), max(0, hi), smin, 255, vmin, 255], [min(180, 180 + lo), 180, smin, 255, vmin, 255]]
            else:
                lo, hi = int(np.percentile(h, 2) - 6), int(np.percentile(h, 98) + 6)
                cols[a.colour] = [[max(0, lo), min(180, hi), smin, 255, vmin, 255]]
            print(f"{a.colour}: {cols[a.colour]}")
            print("saved", paths.save("colours.json", cols))
        return 0
    if not gui_ok():
        raise SystemExit(NO_GUI + "  (or use --sample X,Y,R --colour red on a saved frame)")
    win = "realcam tune  (1 red, 2 green, 3 blue, s save, q quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    state = {"c": "red"}
    names = ["Hmin", "Hmax", "Smin", "Vmin"]

    def load_bars():
        r = cols[state["c"]]
        if state["c"] == "red":
            vals = [r[1][0] if len(r) > 1 else 170, r[0][1], r[0][2], r[0][4]]
        else:
            vals = [r[0][0], r[0][1], r[0][2], r[0][4]]
        for n, v in zip(names, vals):
            cv2.setTrackbarPos(n, win, int(v))

    for n in names:
        cv2.createTrackbar(n, win, 0, 255 if n[0] != "H" else 180, lambda v: None)
    load_bars()
    while True:
        hmin, hmax, smin, vmin = (cv2.getTrackbarPos(n, win) for n in names)
        if state["c"] == "red":     # red: Hmin = start of the high range (e.g. 168), Hmax = end of the low range (e.g. 8)
            cols["red"] = [[0, hmax, smin, 255, vmin, 255], [hmin, 180, smin, 255, vmin, 255]]
        else:
            cols[state["c"]] = [[hmin, hmax, smin, 255, vmin, 255]]
        m = colour_masks(img, cols)[state["c"]]
        show = img.copy()
        show[m == 0] = (show[m == 0] * 0.3).astype(np.uint8)
        for c in blobs(m, float(cols.get("_min_area_px", 150))):
            cv2.drawContours(show, [c], -1, (255, 255, 255), 2)
        cv2.putText(show, state["c"], (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (255, 255, 255), 3)
        sc = 1200.0 / show.shape[1]
        cv2.imshow(win, cv2.resize(show, None, fx=sc, fy=sc))
        k = cv2.waitKey(30) & 0xFF
        if k in (ord("1"), ord("2"), ord("3")):
            state["c"] = COLOUR_ORDER[k - ord("1")]
            load_bars()
        elif k == ord("s"):
            print("saved", paths.save("colours.json", cols))
        elif k == ord("q"):
            break
    cv2.destroyAllWindows()
    return 0


# ------------------------------------------------------------------ find
def cmd_find(a):
    roles = a.roles.split(",")
    frames = frames_for(roles, a.images)
    models = cam_models(frames)
    if not models:
        raise SystemExit("no camera poses: python -m realcam locate")
    s2r_d = paths.load("sheet2robot.json")
    s2r = Sheet2Robot(s2r_d) if s2r_d else None
    pr21_z = a.pr21_z
    if pr21_z is None and s2r is not None and s2r.pr21_z is None:
        try:
            pr = RobotReader(a.host, timeout=1.5).pr(21)
            pr21_z = None if pr is None else pr[2]
        except Exception:
            pass
    t0 = time.time()
    sets = paths.cube_sets()
    which = a.set or ("real" if "real" in sets else None)
    res = find_cubes(frames, models, sets, which, _colours(), s2r, pr21_z)
    out = os.path.join(paths.runs_dir(), f"find_{paths.stamp()}")
    os.makedirs(out, exist_ok=True)
    for r, f in frames.items():
        _save_img(out, f"{r}_raw.jpg", f)
        if r in res["per_cam"]:
            _save_img(out, f"{r}_annotated.jpg", annotate(f.copy(), res["per_cam"][r], res["cubes"]))
    res["time_s"] = round(time.time() - t0, 2)
    res["inputs"] = {"set": a.set, "images": a.images, "pr21_z": pr21_z}
    for r in res["per_cam"]:
        for d in res["per_cam"][r]:
            d.pop("hull", None)
    with open(os.path.join(out, "find.json"), "w") as fh:
        json.dump(res, fh, indent=1, default=float)
    print(f"{len(res['cubes'])} cube(s) in {res['time_s']} s   (per camera: "
          f"{', '.join(f'{r}: {len(v)}' for r, v in res['per_cam'].items())})")
    for b in res["cubes"]:
        s = (f"  {b['kind']:5s} {b['size_mm']:4.0f} mm ({b['set']})  sheet ({b['sheet_x']:6.1f}, {b['sheet_y']:6.1f})"
             f"  yaw {b['sheet_yaw']:4.1f}")
        if "x" in b:
            s += f"  ROBOT X {b['x']:7.1f} Y {b['y']:7.1f}  top {b['top_z']:.1f}  height>PR21 {b['height']}  angle {b['angle']}"
        s += f"  conf {b['confidence']:.2f}  cams {b['n_cams']}  disagree {b['disagree_mm']:.1f} mm"
        print(s)
        for fl in b["flags"]:
            print("      !", fl)
    for w in res["warnings"]:
        print("WARNING:", w)
    print(f"saved {out}  (find.json + images; send this folder if something looks wrong)")
    return 0


# ------------------------------------------------------------------ wrist
def _wrist_blob(colour, image=None):
    f = cv2.imread(image) if image else frames_for(["wrist"])["wrist"]
    m = colour_masks(f, _colours())[colour]
    bs = blobs(m, 300)
    if not bs:
        raise SystemExit(f"no {colour} blob in the wrist image")
    M = cv2.moments(bs[0])
    return f, [M["m10"] / M["m00"], M["m01"] / M["m00"]]


def _pos_or_type(reader, what):
    try:
        p = reader.curpos()
        print(f"    {what}: robot X {p[0]:.2f} Y {p[1]:.2f} Z {p[2]:.2f}")
        return p[:3]
    except Exception:
        v = input(f"    {what}: robot link down - type X Y Z from the pendant: ")
        return [float(x) for x in v.replace(",", " ").split()]


def cmd_wrist_mark(a):
    f, pix = _wrist_blob(a.colour, a.image)
    wm = paths.load("wrist.json", {}) or {}
    wm.update({"mark_px": [round(pix[0], 2), round(pix[1], 2)], "mark_time": paths.stamp(), "mark_colour": a.colour,
               "method": "mark: cube centred under the cup by eye, then raised straight up to the hover height"})
    if a.hover_z is not None:
        wm["hover_z"] = a.hover_z
    _save_img(paths.runs_dir(), f"wrist_mark_{paths.stamp()}.jpg", f)
    print(f"'under the cup' pixel = {wm['mark_px']}   saved", paths.save("wrist.json", wm))
    return 0


def cmd_wrist_scale(a):
    reader = RobotReader(a.host, timeout=2.0)
    print("Cube in view under the wrist camera at the hover height.  YOU make the two moves (pendant or realarm).")
    _, p0 = _wrist_blob(a.colour)
    q0 = _pos_or_type(reader, "start")
    input(f"  1) move the arm about +{a.step:.0f} mm in robot X only (same height), then press Enter ")
    _, p1 = _wrist_blob(a.colour)
    q1 = _pos_or_type(reader, "after move 1")
    input(f"  2) move the arm about +{a.step:.0f} mm in robot Y only (same height), then press Enter ")
    _, p2 = _wrist_blob(a.colour)
    q2 = _pos_or_type(reader, "after move 2")
    s = wrist_scale(p0, p1, p2, np.subtract(q1, q0)[:2], np.subtract(q2, q1)[:2])
    wm = paths.load("wrist.json", {}) or {}
    wm.update(s)
    wm.update({"scale_hover_z": round(float(q0[2]), 2), "scale_time": paths.stamp(),
               "scale_method": "two small known moves (X then Y) read from curpos; A = pixel shift per mm of robot move"})
    print(f"{s['px_per_mm']:.2f} px/mm at Z {q0[2]:.1f}   saved", paths.save("wrist.json", wm))
    return 0


def cmd_wrist_centre(a):
    wm = paths.load("wrist.json", {}) or {}
    if "mark_px" not in wm or "A_px_per_mm" not in wm:
        raise SystemExit("run wrist-mark and wrist-scale first")
    f, pix = _wrist_blob(a.colour, a.image)
    m = wrist_offset(pix, wm["mark_px"], wm["A_px_per_mm"])
    print(f"{a.colour} cube at pixel ({pix[0]:.1f}, {pix[1]:.1f}); cup pixel {wm['mark_px']}")
    print(f"MOVE BY  dX {m[0]:+.1f} mm  dY {m[1]:+.1f} mm  (robot WORLD, same height) to centre the cup over it")
    try:
        p = RobotReader(a.host, timeout=1.5).curpos()
        print(f"  i.e. target X {p[0] + m[0]:.1f}  Y {p[1] + m[1]:.1f}  (now X {p[0]:.1f} Y {p[1]:.1f} Z {p[2]:.1f})")
        if wm.get("scale_hover_z") is not None and abs(p[2] - wm["scale_hover_z"]) > 15:
            print(f"  WARNING: now at Z {p[2]:.0f}, scale measured at Z {wm['scale_hover_z']:.0f}: mm figures off by "
                  "the height ratio; use the same hover height")
    except Exception:
        pass
    return 0



# ------------------------------------------------------------------ plan (a realarm plan FILE; realcam never runs it)
def cmd_plan(a):
    if a.find:
        res = json.load(open(a.find))
    else:
        runs = sorted(glob.glob(os.path.join(paths.runs_dir(), "find_*", "find.json")))
        if not runs:
            raise SystemExit("no find.json yet: python -m realcam find")
        a.find = runs[-1]
        res = json.load(open(a.find))
    cubes = [b for b in res["cubes"] if "x" in b and b["confidence"] >= a.min_conf]
    if a.only:
        cubes = [b for b in cubes if b["kind"] in a.only.split(",")]
    if not cubes:
        raise SystemExit("no confident cube with robot coordinates in " + a.find)
    steps = [{"op": "check", "note": "start: arm at home/hover, vacuum off", "expect": {"holding": False}}]
    warn = []
    from .find import touch_limits as _tl
    dz = _tl().get("real_z_offset", 0.0)          # find works in the robot's own Z (tool 1 = flange); plans use cup tip
    for b in cubes:
        top = float(b["top_z"]) - dz
        r13 = _tl().get("r13", [0.0, 150.0])      # TOUCH's height window from the config (was a fixed 0..150)
        if b.get("height") is not None and not r13[0] <= b["height"] + a.hover <= r13[1]:
            warn.append(f"{b['kind']}: hover is {b['height'] + a.hover:.0f} mm above PR[21] "
                        f"(TOUCH R[13] allows {r13[0]:.0f}..{r13[1]:.0f})")
        if not b.get("in_touch_box", True):
            warn.append(f"{b['kind']}: outside the TOUCH box")
        note = f"{b['kind']} {b['size_mm']:.0f} mm cube (realcam conf {b['confidence']:.2f})"
        sxy = ({"sheet_xy": [round(float(b["sheet_x"]), 2), round(float(b["sheet_y"]), 2)]}
               if b.get("sheet_x") is not None and b.get("sheet_y") is not None else {})   # realarm run --servo
        if a.pick:
            top -= a.press                 # 5 Dec: the cup sat ~10 mm higher than planned at the hover test
            steps.append({"op": "pick", "xyz_mm": [b["x"], b["y"], round(top, 1)], "yaw_deg": 0.0,
                          "speed_pct": a.speed, "approach_mm": a.hover, "part": f"{b['kind']}_cube",
                          "note": "pick " + note, **sxy})
            steps.append({"op": "place", "xyz_mm": [b["x"], b["y"], round(top + 1.0, 1)], "yaw_deg": 0.0,
                          "speed_pct": a.speed, "approach_mm": a.hover, "part": f"{b['kind']}_cube",
                          "note": "put it back where it was", **sxy})
        else:
            steps.append({"op": "move", "xyz_mm": [b["x"], b["y"], round(top + a.hover, 1)], "yaw_deg": 0.0,
                          "speed_pct": a.speed, "part": f"{b['kind']}_cube",
                          "note": f"AIR PICK: hover {a.hover:.0f} mm over the {note}: is the cup centred? (look from 2 sides)"})
            steps.append({"op": "wait", "seconds": a.wait, "note": "look: cup centred over the cube?"})
    plan = {"name": f"realcam {'pick' if a.pick else 'air pick'} {paths.stamp()}", "source": "realcam",
            "made_by": "python -m realcam plan (from " + os.path.relpath(a.find, paths.ROOT) + "; never sent to a robot)",
            "frame": "LR Mate world frame, mm, cup tip", "steps": steps}
    out = a.out or os.path.join(paths.runs_dir(), f"{'pick' if a.pick else 'airpick'}_{paths.stamp()}.json")
    with open(out, "w") as fh:
        json.dump(plan, fh, indent=1)
    for w in warn:
        print("WARNING:", w)
    print(f"wrote {out}  ({len(cubes)} cube(s))")
    print(f"next:  python -m realarm dryrun {os.path.relpath(out, paths.ROOT)}   then (you, T1, deadman):  "
          f"python -m realarm run {os.path.relpath(out, paths.ROOT)} --real --step")
    return 0



# ------------------------------------------------------------------ record / export / review
def _sources(roles):
    cfg = cams_cfg()
    src, caps = {}, []
    for r in roles:
        if r not in cfg:
            continue
        try:
            cap, info = open_role(r, cfg)
        except SystemExit as e:
            print(" ", e)
            continue
        print(f"  {r}: index {info['index']} {info['size']} {info.get('fourcc')}")
        caps.append(cap)
        src[r] = (lambda c: (lambda: c.read()[1]))(cap)
    if not src:
        raise SystemExit("no camera opened: python -m realcam list")
    return src, caps


def cmd_record(a):
    from .record import run_record, run_scenes
    src, caps = _sources(a.roles.split(","))
    gui = gui_ok()
    if not gui:
        print("(no window: " + NO_GUI + ")  Using console lines instead of keys.")
    try:
        if a.scenes:
            run_scenes(a, src, gui)
        else:
            reader = None if a.no_robot else RobotReader(a.host, timeout=1.0)
            out = run_record(a, src, reader, gui)
            if a.lerobot:
                from .record import export
                print(export(out))
    finally:
        for c in caps:
            c.release()
    return 0


def cmd_export(a):
    from .record import export
    r = export(a.folder, a.out, a.fallback)
    print(f"{r['episodes']} episode(s) -> {r['out']}  [{r['how']}]")
    return 0


def cmd_review(a):
    from .record import review
    for p in review(a.folder):
        print("contact sheet:", p)
    return 0


# ------------------------------------------------------------------ selftest
def cmd_selftest(a):
    from .selftest import run
    r = run(verbose=True)
    print(f"worst position error {r['worst_mm']:.2f} mm, worst yaw error {r['worst_yaw_deg']:.1f} deg "
          f"-> {'PASS' if r['worst_mm'] < 3 else 'FAIL'} (< 3 mm)")
    return 0 if r["worst_mm"] < 3 else 1


def cmd_process(a):
    from .process import process
    process(a.folder, a.set, a.save_poses)
    return 0


def cmd_watch(a):
    from .watch import STATUS_FILE, run_watch
    return run_watch(tuple(r for r in a.roles.split(",") if r), once=a.once, period=a.period,
                     min_markers=a.min_markers, max_jump_px=a.max_jump, max_drift_deg=a.max_drift,
                     images=a.images, path=a.out or STATUS_FILE)


# ------------------------------------------------------------------ bricks (5 Dec): find + plan
def _latest_bricks():
    runs = sorted(glob.glob(os.path.join(paths.runs_dir(), "bricks_*", "bricks.json")))
    if not runs:
        raise SystemExit("no bricks.json yet: python -m realcam bricks find")
    return runs[-1]


def cmd_bricks_find(a):
    from .find import annotate_bricks, bricks_cfg, find_bricks
    roles = a.roles.split(",")
    frames = frames_for(roles, a.images)
    models = cam_models(frames)
    if not models:
        raise SystemExit("no camera poses: python -m realcam locate")
    s2r_d = paths.load("sheet2robot.json")
    s2r = Sheet2Robot(s2r_d) if s2r_d else None
    pr21_z = a.pr21_z
    if pr21_z is None and s2r is not None and s2r.pr21_z is None:
        try:
            pr = RobotReader(a.host, timeout=1.5).pr(21)
            pr21_z = None if pr is None else pr[2]
        except Exception:
            pass
    cfg = bricks_cfg()
    on = list(cfg.get("colours_on", ["tan"]))
    if a.white and "white" not in on:
        on.append("white")
    kinds = a.kinds.split(",") if a.kinds else None
    t0 = time.time()
    res = find_bricks(frames, models, cfg, s2r, pr21_z, colours_on=on, kinds=kinds)
    out = os.path.join(paths.runs_dir(), f"bricks_{paths.stamp()}")
    os.makedirs(out, exist_ok=True)
    for r, f in frames.items():
        _save_img(out, f"{r}_raw.jpg", f)
        if r in res["per_cam"]:
            _save_img(out, f"{r}_annotated.jpg", annotate_bricks(f.copy(), res["per_cam"][r], res["bricks"]))
    res["time_s"] = round(time.time() - t0, 2)
    res["inputs"] = {"images": a.images, "pr21_z": pr21_z, "white": bool(a.white), "kinds": kinds}
    for r in res["per_cam"]:
        for d in res["per_cam"][r]:
            for h in d["hyps"].values():
                h.pop("hull", None)
    with open(os.path.join(out, "bricks.json"), "w") as fh:
        json.dump(res, fh, indent=1, default=float)
    print(f"{len(res['bricks'])} brick(s) in {res['time_s']} s   (kinds tried: {', '.join(res['kinds_tried'])}; "
          f"colours: {', '.join(res['colours_on'])})")
    for n, b in enumerate(res["bricks"], 1):
        s = (f"  {n}. {b['id']:12s} {b['L']:.0f}x{b['W']:.0f}x{b['H']:.1f}  sheet ({b['sheet_x']:6.1f}, {b['sheet_y']:6.1f})"
             f" yaw {b['sheet_yaw']:5.1f}")
        if "x" in b:
            s += f"  ROBOT X {b['x']:7.1f} Y {b['y']:7.1f} yaw {b['yaw']:6.1f}  top {b['height']} mm above PR[21]"
        s += f"  conf {b['confidence']:.2f}  cams {b['n_cams']}  disagree {b['disagree_mm']:.1f} mm"
        print(s)
        for fl in b["flags"]:
            print("      !", fl)
    for w in res["warnings"]:
        print("WARNING:", w)
    print(f"saved {out}  (bricks.json + images; send this folder if something looks wrong)")
    return 0


def _xy(s):
    v = [float(t) for t in s.replace(" ", "").split(",")]
    if len(v) != 2:
        raise SystemExit(f"{s!r}: give X,Y")
    return v


def cmd_bricks_plan(a):
    from realarm import brickplan as BP
    src = a.find or _latest_bricks()
    res = json.load(open(src))
    s2r_d = paths.load("sheet2robot.json")
    s2r = Sheet2Robot(s2r_d) if s2r_d else None
    try:
        w = BP.World.from_find(res, min_conf=a.min_conf, s2r=s2r, press=a.press, hover=a.hover, speed=a.speed)
        for n in w.notes:
            print("note:", n)
        if a.what == "rotate":
            plan = BP.plan_rotate(w, a.brick or BP.default_brick(w).id, 90.0 if a.deg is None else a.deg)
        elif a.what == "move":
            if a.brick is None:
                raise SystemExit("move needs --brick (number or id from bricks find)")
            x = y = None
            if a.to:
                x, y = _xy(a.to)
            elif a.to_sheet:
                if s2r is None:
                    raise SystemExit("--to-sheet needs realcam/sheet2robot.json")
                x, y = s2r.to_robot(*_xy(a.to_sheet))
            elif a.by:
                b = w.get(a.brick)
                dx, dy = _xy(a.by)
                x, y = b.x + dx, b.y + dy
            plan = BP.plan_move(w, a.brick, x, y, yaw=a.yaw, turn=a.deg if a.yaw is None else None)
        elif a.what == "stack":
            if a.count and a.count > 2 or (a.top is None):
                plan = BP.plan_tower(w, max(2, a.count or 2), base=a.base, tops=[a.top] if a.top else None,
                                     cross=a.cross)
            else:
                plan = BP.plan_stack(w, a.top, a.base or BP.default_base(w).id, offset=a.offset, cross=a.cross)
        elif a.what == "tower":
            plan = BP.plan_tower(w, a.count or 2, base=a.base, cross=a.cross)
        elif a.what == "build":
            if not a.spec:
                raise SystemExit("build needs --spec build.json (see realarm/brickplan.py plan_build)")
            plan = BP.plan_build(w, json.load(open(a.spec)))
        else:
            raise SystemExit(f"unknown: {a.what}")
    except BP.BrickPlanError as e:
        print(f"REFUSED: {e}")
        print("Nothing was written. Nothing was sent to the robot.")
        return 2
    plan["made_from"] = os.path.relpath(src, paths.ROOT)
    out = a.out or os.path.join(paths.runs_dir(), f"brick_{a.what}_{paths.stamp()}.json")
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, "w") as fh:
        json.dump(plan, fh, indent=1)
    sm = plan["bricks"]["summary"]
    print(f"plan: {plan['name']}  ({sm['transfers']} brick move(s), travel height {sm['travel_h']:.0f} mm above the "
          f"sheet, about {sm['est_real_s']} s on the real arm)")
    for m in plan["bricks"]["moves"]:
        print(f"  {m['brick']}: ({m['from'][0]:.0f}, {m['from'][1]:.0f}) yaw {m['from'][2]:.0f} -> ({m['to'][0]:.0f}, "
              f"{m['to'][1]:.0f}) yaw {m['to'][2]:.0f}   turn {m['turn']:+.0f} (R[15] {m['a_pick']:+.0f} -> "
              f"{m['a_place']:+.0f})  top {m['place_top']:.1f} mm" + (f"  on {', '.join(m['on'])}" if m["on"] else ""))
    for wn in plan["bricks"]["warnings"]:
        print("WARNING:", wn)
    print(f"wrote {out}")
    print(f"next:  python -m realarm dryrun {os.path.relpath(out, paths.ROOT)}")
    return 0


def cmd_bricks(a):
    return cmd_bricks_find(a) if a.bcmd == "find" else cmd_bricks_plan(a)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m realcam", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("list")
    p.add_argument("--max", type=int, default=6)
    p.add_argument("--assign", help="A=1,B=2,wrist=0 (no prompts)")
    p.add_argument("--res", default="1920x1080")
    p.set_defaults(fn=cmd_list)
    p = sp.add_parser("view")
    p.add_argument("--snap", action="store_true")
    p.add_argument("--roles", default="A,B,wrist")
    p.add_argument("--set", help="cube set: original, large, or a set in realcam/cubes.json (default: real if that file has one)")
    p.set_defaults(fn=cmd_view)
    p = sp.add_parser("calib-intrinsics")
    p.add_argument("--cam", required=True)
    p.add_argument("--sheet", action="store_true", help="refine the focal length from the sheet as the camera sees it now")
    p.add_argument("--chess", help="inner corners, e.g. 9x6")
    p.add_argument("--square", type=float, default=25.0)
    p.add_argument("--images", help="glob of saved views (sheet or chessboard)")
    p.add_argument("--live", type=int, default=0, help="grab N views 2 s apart while you move the board")
    p.set_defaults(fn=cmd_intrinsics)
    p = sp.add_parser("locate")
    p.add_argument("--images")
    p.add_argument("--roles", default="A,B")
    p.add_argument("--min", type=int, default=8)
    p.set_defaults(fn=cmd_locate)
    p = sp.add_parser("sheet2robot")
    p.add_argument("--host", default=HOST)
    p.add_argument("--ids", default=",".join(map(str, TOUCH_IDS[:4])))
    p.add_argument("--points", help="json [{id, x, y, z}] instead of prompting")
    p.add_argument("--pr21", help="X,Y,Z[,W,P,R] if the link is down")
    p.add_argument("--fallback", action="store_true", help="no touching: PR[21] over a marker + orientation guess")
    p.add_argument("--under-id", type=int, default=14)
    p.add_argument("--sheet-x-dir", default="+Y", choices=["+X", "-X", "+Y", "-Y"])
    p.add_argument("--plate-z", type=float)
    p.set_defaults(fn=cmd_sheet2robot)
    p = sp.add_parser("tune")
    p.add_argument("--cam", default="A")
    p.add_argument("--image")
    p.add_argument("--sample", help="X,Y,R pixel square to read HSV from")
    p.add_argument("--colour", choices=COLOUR_ORDER)
    p.set_defaults(fn=cmd_tune)
    p = sp.add_parser("find")
    p.add_argument("--set", help="cube set: original, large, or a set in realcam/cubes.json (default: real if that file has one)")
    p.add_argument("--images")
    p.add_argument("--roles", default="A,B")
    p.add_argument("--pr21-z", type=float)
    p.add_argument("--host", default=HOST)
    p.set_defaults(fn=cmd_find)
    for name, fn in (("wrist-mark", cmd_wrist_mark), ("wrist-scale", cmd_wrist_scale), ("wrist-centre", cmd_wrist_centre)):
        p = sp.add_parser(name)
        p.add_argument("--colour", default="red", choices=COLOUR_ORDER)
        p.add_argument("--image")
        p.add_argument("--host", default=HOST)
        p.add_argument("--step", type=float, default=20.0)
        p.add_argument("--hover-z", type=float)
        p.set_defaults(fn=fn)
    p = sp.add_parser("plan")
    p.add_argument("--press", type=float, default=10.0, help="pick: go this many mm below the cube top the cameras give (cup spring takes it)")
    p.add_argument("--find", help="find.json (default: the newest in runs/realcam)")
    p.add_argument("--hover", type=float, default=50.0)
    p.add_argument("--pick", action="store_true", help="pick + put back (manual vacuum) instead of air hovers")
    p.add_argument("--speed", type=float, default=10.0)
    p.add_argument("--wait", type=float, default=3.0)
    p.add_argument("--min-conf", type=float, default=0.5)
    p.add_argument("--only", help="red,green,blue")
    p.add_argument("--out")
    p.set_defaults(fn=cmd_plan)
    p = sp.add_parser("record")
    p.add_argument("--rate", type=float, default=10.0)
    p.add_argument("--size", default="960x540", help="stream size (the cameras stay at cams.json's resolution)")
    p.add_argument("--still-every", type=float, default=0.0, help="also save a full-resolution still every N s")
    p.add_argument("--roles", default="A,B,wrist")
    p.add_argument("--host", default=HOST)
    p.add_argument("--no-robot", action="store_true")
    p.add_argument("--auto-r10", action="store_true", help="new episode when TOUCH starts (R[10] -> 1) after 3 s idle")
    p.add_argument("--scenes", action="store_true", help="static scenes: Space saves synced stills + find labels")
    p.add_argument("--set", help="cube set: original, large, or a set in realcam/cubes.json (default: real if that file has one)")
    p.add_argument("--lerobot", action="store_true", help="export to LeRobot when recording stops")
    p.add_argument("--status", action="store_true",
                   help="also write runs/realarm/vision_status.json for realarm AUTO (pole cameras A,B)")
    p.set_defaults(fn=cmd_record)
    p = sp.add_parser("export")
    p.add_argument("folder")
    p.add_argument("--out")
    p.add_argument("--fallback", action="store_true", help="skip LeRobot; write the parquet/png fallback")
    p.set_defaults(fn=cmd_export)
    p = sp.add_parser("review")
    p.add_argument("folder")
    p.set_defaults(fn=cmd_review)
    p = sp.add_parser("selftest")
    p.set_defaults(fn=cmd_selftest)
    p = sp.add_parser("process", help="calibrate and label a recording afterwards, from the footage itself")
    p.add_argument("folder")
    p.add_argument("--set", help="cube set: original, large, or a set in realcam/cubes.json (default: real if that file has one)")
    p.add_argument("--save-poses", action="store_true", help="also save the poses found as realcam/poses.json")
    p.set_defaults(fn=cmd_process)
    p = sp.add_parser("watch", help="camera status for realarm AUTO (sheet seen, camera knocked)")
    p.add_argument("--roles", default="A,B")
    p.add_argument("--once", action="store_true")
    p.add_argument("--period", type=float, default=0.5)
    p.add_argument("--min-markers", type=int, default=6)
    p.add_argument("--max-jump", type=float, default=3.0, help="pixels (at 1920 wide) markers may jump between checks before the camera counts as moving")
    p.add_argument("--max-drift", type=float, default=8.0, help="degrees a camera may have turned since locate before it must be re-mounted (small drift is re-measured every look)")
    p.add_argument("--images")
    p.add_argument("--out", help="status file (default runs/realarm/vision_status.json)")
    p.set_defaults(fn=cmd_watch)
    p = sp.add_parser("bricks", help="toy bricks: find them, plan pick / rotate / place / stack (5 Dec)")
    bsp = p.add_subparsers(dest="bcmd", required=True)
    q = bsp.add_parser("find", help="READ-ONLY: bricks with the pole cameras")
    q.add_argument("--images")
    q.add_argument("--roles", default="A,B")
    q.add_argument("--pr21-z", type=float)
    q.add_argument("--host", default=HOST)
    q.add_argument("--white", action="store_true", help="also look for WHITE bricks (only on a dark mat)")
    q.add_argument("--kinds", help="kinds to try, e.g. D2,D7 (default: bricks.json 'find')")
    q.set_defaults(fn=cmd_bricks)
    q = bsp.add_parser("plan", help="write a realarm plan file (validated; never sent to the robot)")
    q.add_argument("what", choices=("rotate", "move", "stack", "tower", "build"))
    q.add_argument("--find", help="bricks.json (default: the newest in runs/realcam)")
    q.add_argument("--brick", help="the brick to pick: its number or id from 'bricks find' (default: nearest the sheet centre)")
    q.add_argument("--deg", type=float, help="rotate (default 90) / move: turn by this many degrees (+ = counter-clockwise from above)")
    q.add_argument("--to", help="move: robot X,Y of the brick centre")
    q.add_argument("--to-sheet", help="move: sheet X,Y (mm) of the brick centre")
    q.add_argument("--by", help="move: shift by robot dX,dY")
    q.add_argument("--yaw", type=float, help="move: final robot yaw (default: turned by --deg if given, else as it is)")
    q.add_argument("--top", help="stack: the brick to put on top")
    q.add_argument("--base", help="stack / tower: the brick to build on (default: nearest the sheet centre)")
    q.add_argument("--offset", type=float, help="stack: shift along the base's length, mm (default: smallest on the stud grid)")
    q.add_argument("--cross", action="store_true", help="stack: cross the brick below at 90 deg (untested on the real bricks)")
    q.add_argument("--count", type=int, help="tower / stack: number of bricks in the tower (D2: 3 at most)")
    q.add_argument("--spec", help="build: the placements JSON")
    q.add_argument("--press", type=float, default=15.0, help="mm the cup presses into the brick top (pick and place)")
    q.add_argument("--hover", type=float, default=50.0)
    q.add_argument("--speed", type=float, default=20.0)
    q.add_argument("--min-conf", type=float, default=0.6)
    q.add_argument("--out")
    q.set_defaults(fn=cmd_bricks)
    a = ap.parse_args(argv)
    return a.fn(a)


if __name__ == "__main__":
    sys.exit(main())
