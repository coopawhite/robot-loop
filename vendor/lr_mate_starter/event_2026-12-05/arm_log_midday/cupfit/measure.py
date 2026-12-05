"""Find the yellow 2x4 brick on the sheet in each arm shot and camera; top-face centre and long-axis angle in robot XY.
Uses the kit's realcam (read-only): sheet markers -> live camera pose -> brick box fit at the known top height -> sheet2robot."""
from __future__ import annotations

import glob
import json
import math
import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, "/home/claude/kit")

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from realcam.calib import Sheet2Robot  # noqa: E402
from realcam.find import _Fitter  # noqa: E402
from realcam.geometry import box_corners, pixel_to_plane, pose_Rt, project  # noqa: E402
from realcam.sheet import SHEET_H, SHEET_W, detect_markers, locate_camera  # noqa: E402

FIX = "/home/claude/robot-loop-armlog/tests/fixtures/arm"
OUT = "/home/claude/cupfit"
L, W, H = 128.0, 64.0, 37.34
POSES = json.load(open("/home/claude/kit/realcam/poses.json"))
S2R = Sheet2Robot(json.load(open("/home/claude/kit/realcam/sheet2robot.json")))
ROLE = {"cam_a": "A", "cam_b": "B"}
HSV_LO, HSV_HI = (7, 70, 70), (27, 255, 255)


def cam_model(img, role, fx=None):
    p = POSES[role]
    K = np.array(p["K"], float)
    if fx is not None:
        K[0, 0] = K[1, 1] = fx
    d = np.array(p.get("dist", [0.0] * 5), float)
    R, t = pose_Rt(p)
    src = "saved"
    m = detect_markers(img)
    try:
        live = locate_camera(m, K, d, 8)
        if live["rms_px"] <= 2.5:
            R, t = pose_Rt(live)
            src = f"live {live['n_markers']} markers rms {live['rms_px']:.2f}px"
    except ValueError:
        pass
    return K, d, R, t, src


def sheet_gate(shape, K, d, R, t):
    pad = 8.0
    pts = []
    for z in (0.0, -H - 10.0):
        pts += [[-pad, -pad, z], [SHEET_W + pad, -pad, z], [SHEET_W + pad, SHEET_H + pad, z], [-pad, SHEET_H + pad, z]]
    p = project(np.array(pts), K, d, R, t)
    g = np.zeros(shape[:2], np.uint8)
    cv2.fillConvexPoly(g, cv2.convexHull(p.astype(np.float32)).astype(np.int32), 255)
    return g


def yellow_blob(img, gate):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, np.array(HSV_LO, np.uint8), np.array(HSV_HI, np.uint8)) & gate
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cs = sorted(cs, key=cv2.contourArea, reverse=True)
    return (cs[0] if cs else None), m


def measure(img, role, fx=None):
    K, d, R, t, src = cam_model(img, role, fx)
    gate = sheet_gate(img.shape, K, d, R, t)
    c, mask = yellow_blob(img, gate)
    if c is None or cv2.contourArea(c) < 2000:
        return None
    M = cv2.moments(c)
    uv = np.array([[M["m10"] / M["m00"], M["m01"] / M["m00"]]])
    p = pixel_to_plane(uv, K, d, R, t, -0.75 * H)[0]
    res = {"pose_src": src, "blob_px": float(M["m00"])}
    for mode in ("topin", "iou"):
        f = _Fitter(c, K, d, R, t, L, img.shape, False, dims=(L, W, H), sym=180.0, mode=mode)
        v, x, y, a = f.fit(float(p[0]), float(p[1]), starts=4)
        X, Y = S2R.to_robot(x, y)
        ang = (S2R.yaw_to_robot(a)) % 180.0
        res[mode] = {"score": v, "sheet": [x, y, a], "X": X, "Y": Y, "angle": ang}
    res["_draw"] = (K, d, R, t, c)
    return res


def overlay(img, r, title, path):
    K, d, R, t, c = r["_draw"]
    o = img.copy()
    cv2.drawContours(o, [c], -1, (255, 0, 255), 1)
    for mode, col in (("topin", (0, 255, 0)), ("iou", (255, 255, 0))):
        x, y, a = r[mode]["sheet"]
        P = box_corners(x, y, a, L, W, H)
        q = project(P, K, d, R, t).astype(np.int32)
        cv2.polylines(o, [q[:4]], True, col, 2)
        cv2.polylines(o, [q[4:]], True, col, 1)
        for i in range(4):
            cv2.line(o, tuple(q[i]), tuple(q[i + 4]), col, 1)
        ctr = project(np.array([[x, y, -H]]), K, d, R, t)[0].astype(int)
        cv2.drawMarker(o, tuple(ctr), col, cv2.MARKER_CROSS, 24, 2)
        ax = project(np.array([[x - 70 * math.cos(math.radians(a)), y - 70 * math.sin(math.radians(a)), -H],
                               [x + 70 * math.cos(math.radians(a)), y + 70 * math.sin(math.radians(a)), -H]]), K, d, R, t)
        cv2.line(o, tuple(ax[0].astype(int)), tuple(ax[1].astype(int)), col, 1)
    lines = [title, r["pose_src"]]
    for mode in ("topin", "iou"):
        m = r[mode]
        lines.append(f"{mode}: robot ({m['X']:.1f}, {m['Y']:.1f}) long axis {m['angle']:.1f} deg  score {m['score']:.3f}")
    yy = 30
    for s in lines:
        cv2.putText(o, s, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(o, s, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 1)
        yy += 32
    cv2.imwrite(path, o, [cv2.IMWRITE_JPEG_QUALITY, 85])


def shots():
    return sorted(os.path.basename(p) for p in glob.glob(f"{FIX}/shuffle_*") + [f"{FIX}/yellow_1"]
                  if os.path.isfile(f"{p}/cam_a.jpg") and os.path.isfile(f"{p}/cam_b.jpg")
                  and os.path.isfile(f"{p}/positions.json"))


def main(fx=None, tag=""):
    os.makedirs(f"{OUT}/overlays", exist_ok=True)
    rows = []
    for s in shots():
        pos = json.load(open(f"{FIX}/{s}/positions.json"))
        b = [b for b in pos["bricks"] if b["kind"].startswith("yellow")][0]
        row = {"shot": s, "fx": float(b["x"]), "fy": float(b["y"]), "r15": float(b["angle"]),
               "r": float(b["r"]), "cams": {}}
        for cam in ("cam_a", "cam_b"):
            img = cv2.imread(f"{FIX}/{s}/{cam}.jpg")
            r = measure(img, ROLE[cam], fx)
            if r is None:
                row["cams"][cam] = None
                continue
            if not tag:
                overlay(img, r, f"{s} {cam}  flange ({b['x']}, {b['y']}) R15 {b['angle']}", f"{OUT}/overlays/{s}_{cam}.jpg")
            r.pop("_draw")
            row["cams"][cam] = r
        rows.append(row)
    json.dump(rows, open(f"{OUT}/measure{tag}.json", "w"), indent=1)
    return rows


if __name__ == "__main__":
    fx = float(sys.argv[1]) if len(sys.argv) > 1 else None
    rows = main(fx, f"_fx{int(fx)}" if fx else "")
    for row in rows:
        for cam, r in row["cams"].items():
            if r is None:
                print(row["shot"], cam, "NOT FOUND")
                continue
            a, i = r["topin"], r["iou"]
            print(f"{row['shot']:11s} {cam} {r['pose_src']:28s} topin ({a['X']:8.2f},{a['Y']:7.2f}) {a['angle']:6.1f} s{a['score']:.3f} | "
                  f"iou ({i['X']:8.2f},{i['Y']:7.2f}) {i['angle']:6.1f} s{i['score']:.3f}")
