"""Validate the WORLD-frame camera models in cell_measured.json against the real images of 5 Dec.

1. Sheet markers: the 24 markers' corners in the robot WORLD frame (from sheet2robot + PR[21] Z) are projected
   through each camera's world model (R_cam_from_world, t, K) and compared with cv2.aruco detections in
   locate_20261205_104804/{A,B}_raw.jpg.  If the frame composition were wrong this would be tens to hundreds of px.
2. Robot touches: the 7 points the ROBOT touched (flange Z - 250.283) are projected and compared with the
   detected centres of the touched markers.  This ties the cameras to the robot's own measurements.
3. Robot pose overlay: at 10:47:55 .. 10:52:26 the arm sat still at flange (-148.494, 412.414, 359.069,
   W -174.78, P -0.375, R 39.565) (runs/event_check_cams.txt, run precheck 10:52:26), so the cup and flange in
   the 10:48:04 images are drawn where the model puts them: check by eye in the PNGs.
4. Tool markers (static, fresh frames): find_20261205_105346 images were taken with the arm still at cup
   (-221.0, 403.78, -229.6) (kit frame; flange Z +250.283).  Marker 49 (A) and 48 (B) are located by single-marker
   PnP and expressed in the flange frame.

Writes validation/validation_report.json and validation/*.png.  Run:  python3 validate_cameras.py
"""
from __future__ import annotations

import json
import math
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SNAP = "/home/claude/handover/dell_snapshot_20261205"
LOC = f"{SNAP}/runs/realcam/locate_20261205_104804"
FIND = f"{SNAP}/runs/realcam/find_20261205_105346"
OUT = os.path.join(HERE, "validation")

CELL = json.load(open(os.path.join(HERE, "cell_measured.json")))
L_CUP = CELL["tool"]["flange_to_cup_tip_mm"]["value"][2]
ROBOT_AT_LOCATE = [-148.494, 412.414, 359.069, -174.78, -0.375, 39.565]    # flange, read 10:47:55
CUP_AT_FIND_KIT = [-221.0, 403.78, -229.6]                                  # cup tip (kit frame), 10:52:46..10:53:55


def wpr(w, p, r):
    w, p, r = map(math.radians, (w, p, r))
    Rx = np.array([[1, 0, 0], [0, math.cos(w), -math.sin(w)], [0, math.sin(w), math.cos(w)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(r), -math.sin(r), 0], [math.sin(r), math.cos(r), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def detector():
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.cornerRefinementWinSize = 5
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), p)


def detect(img):
    c, ids, _ = detector().detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    out = {}
    if ids is not None:
        for i, cc in zip(ids.ravel(), c):
            out.setdefault(int(i), cc.reshape(4, 2).astype(float))
    return out


class WorldCam:
    def __init__(self, role):
        cm = CELL["cameras"][role]
        e, k = cm["extrinsics"], cm["intrinsics"]
        self.R = np.array(e["R_cam_from_world"], float)
        self.t = np.array(e["t_cam_from_world_mm"], float)
        self.K = np.array(k["K"], float)
        self.dist = np.array(k["dist_k1k2p1p2k3"], float)
        self.C = np.array(e["position_world_mm"], float)

    def project(self, Pw):
        Pw = np.asarray(Pw, float).reshape(-1, 3)
        rv, _ = cv2.Rodrigues(self.R)
        p, _ = cv2.projectPoints(Pw, rv, self.t, self.K, self.dist)
        return p.reshape(-1, 2)

    def in_front(self, Pw):
        return ((self.R @ np.asarray(Pw, float).reshape(-1, 3).T).T + self.t)[:, 2] > 0


def flange_T(pose):
    T = np.eye(4)
    T[:3, :3] = wpr(*pose[3:])
    T[:3, 3] = pose[:3]
    return T


def poly(img, pts, col, th=2, closed=True):
    cv2.polylines(img, [np.round(pts).astype(np.int32)], closed, col, th, cv2.LINE_AA)


def usd_check(markers):
    """Project the sheet marker corners with the USD cameras in usd/cell.usda (USD convention: -Z forward, +Y up,
    focalLength / horizontalAperture) and compare with the OpenCV world model: proves the USD placement."""
    try:
        from pxr import Usd, UsdGeom, Gf
    except ImportError:
        return {"skipped": "usd-core not installed"}
    stage = Usd.Stage.Open(os.path.join(HERE, "usd", "cell.usda"))
    out = {}
    for role in ("A", "B"):
        cam = UsdGeom.Camera(stage.GetPrimAtPath(f"/World/Cell/Cam{role}"))
        M = np.array(cam.ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T     # column-vector form, metres
        Minv = np.linalg.inv(M)
        f = cam.GetFocalLengthAttr().Get()
        ha = cam.GetHorizontalApertureAttr().Get()
        va = cam.GetVerticalApertureAttr().Get()
        W, Hh = 1920, 1080
        wc = WorldCam(role)
        errs = []
        for m in markers.values():
            P = np.array(m["corners_world_mm_TL_TR_BR_BL"], float) / 1000.0
            Pl = (Minv @ np.c_[P, np.ones(4)].T).T[:, :3]
            u = W / 2 + (Pl[:, 0] / -Pl[:, 2]) * f / ha * W
            v = Hh / 2 - (Pl[:, 1] / -Pl[:, 2]) * f / va * Hh
            errs.extend(np.linalg.norm(np.c_[u, v] - wc.project(m["corners_world_mm_TL_TR_BR_BL"]), axis=1).tolist())
        out[role] = {"max_px_diff_usd_vs_opencv": round(float(np.max(errs)), 4), "focalLength": f,
                     "horizontalAperture": ha, "verticalAperture": va}
    return out


def main():
    os.makedirs(OUT, exist_ok=True)
    report = {"images": LOC, "cameras": {}}
    markers = {m["id"]: m for m in CELL["sheet"]["markers"]}
    tp = CELL["sheet"]["touched_points"]
    for role in ("A", "B"):
        cam = WorldCam(role)
        img = cv2.imread(f"{LOC}/{role}_raw.jpg")
        det = detect(img)
        sheet_ids = sorted(i for i in det if i < 24)
        errs, per = [], {}
        over = img.copy()
        for i in sheet_ids:
            pr = cam.project(markers[i]["corners_world_mm_TL_TR_BR_BL"])
            e = np.linalg.norm(pr - det[i], axis=1)
            errs.extend(e.tolist())
            per[i] = round(float(np.sqrt(np.mean(e ** 2))), 3)
            poly(over, det[i], (0, 0, 255), 2)              # detected: red
            poly(over, pr, (0, 255, 0), 1)                  # projected from WORLD: green
        errs = np.array(errs)
        rms = float(np.sqrt(np.mean(errs ** 2)))
        # robot-touched points vs detected marker centres
        tch = []
        for i, Pw in zip(tp["ids"], tp["cup_tip_world_mm"]):
            if i in det:
                pp = cam.project(Pw)[0]
                d = float(np.linalg.norm(pp - det[i].mean(0)))
                tch.append({"id": i, "px": round(d, 2), "mm_at_sheet": round(d * np.linalg.norm(cam.C - np.array(Pw)) / cam.K[0, 0], 2)})
                cv2.drawMarker(over, tuple(int(v) for v in pp), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 22, 2)
        tpx = np.array([t["px"] for t in tch])
        # sheet outline, world axes, robot base, J1 axis, PR[21]
        poly(over, cam.project(CELL["sheet"]["outline_world_mm_TL_TR_BR_BL"]), (255, 0, 255), 2)
        O = np.array([0.0, 0.0, 0.0])
        B = np.array([0.0, 0.0, -330.0])
        for P0, lbl in ((O, "WORLD origin (J2 height)"), (B, "robot base origin (mount face, Z -330)")):
            ax = [P0, P0 + [100, 0, 0], P0 + [0, 100, 0], P0 + [0, 0, 100]]
            if cam.in_front(ax).all():
                q = cam.project(ax)
                for j, col in ((1, (0, 0, 255)), (2, (0, 200, 0)), (3, (255, 0, 0))):
                    cv2.arrowedLine(over, tuple(int(v) for v in q[0]), tuple(int(v) for v in q[j]), col, 3, cv2.LINE_AA, tipLength=0.15)
                cv2.putText(over, lbl, (int(q[0][0]) + 8, int(q[0][1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        q = cam.project([B, O])
        cv2.line(over, tuple(int(v) for v in q[0]), tuple(int(v) for v in q[1]), (0, 255, 255), 2, cv2.LINE_AA)
        pr21 = CELL["pr21"]["cup_tip_world_mm"]["value"]
        q = cam.project(pr21)[0]
        cv2.drawMarker(over, tuple(int(v) for v in q), (0, 165, 255), cv2.MARKER_CROSS, 30, 3)
        cv2.putText(over, "PR[21] cup tip", (int(q[0]) + 10, int(q[1]) + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)
        # robot at the time of the picture: flange and cup tip (and the cup lip circle)
        Tf = flange_T(ROBOT_AT_LOCATE)
        cup = Tf[:3, :3] @ [0, 0, L_CUP] + Tf[:3, 3]
        q = cam.project([Tf[:3, 3], cup])
        cv2.line(over, tuple(int(v) for v in q[0]), tuple(int(v) for v in q[1]), (255, 255, 0), 3, cv2.LINE_AA)
        ring = [Tf[:3, :3] @ [21 * math.cos(a), 21 * math.sin(a), L_CUP] + Tf[:3, 3] for a in np.linspace(0, 2 * math.pi, 37)]
        poly(over, cam.project(ring), (255, 255, 0), 2)
        cv2.putText(over, "model: flange -> cup tip (arm pose 10:47:55)", (int(q[1][0]) + 12, int(q[1][1])),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        cv2.putText(over, f"cam {role}: WORLD-frame model vs detected sheet markers: RMS {rms:.2f} px (n={len(errs)} corners)",
                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 3)
        cv2.putText(over, "red = detected, green = projected, magenta x = robot-touched points, orange + = PR[21]",
                    (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.imwrite(os.path.join(OUT, f"overlay_{role}.png"), over)
        report["cameras"][role] = {
            "n_sheet_markers_detected": len(sheet_ids), "n_corners": int(len(errs)),
            "reproj_rms_px": round(rms, 3), "reproj_max_px": round(float(errs.max()), 3),
            "reproj_median_px": round(float(np.median(errs)), 3),
            "poses_json_rms_px": CELL["cameras"][role]["extrinsics"]["locate_rms_px"],
            "per_marker_rms_px": per,
            "robot_touch_check": {"points": tch, "rms_px": round(float(np.sqrt(np.mean(tpx ** 2))), 2) if len(tpx) else None},
            "robot_base_origin_px": [round(float(v), 1) for v in cam.project(B)[0]],
            "world_origin_px": [round(float(v), 1) for v in cam.project(O)[0]],
            "cup_tip_at_locate_px": [round(float(v), 1) for v in cam.project(cup)[0]],
            "overlay_png": f"validation/overlay_{role}.png",
        }

    # 4. tool markers from static, fresh frames (find_20261205_105346)
    cup_w = np.array(CUP_AT_FIND_KIT, float)
    Tf = flange_T([cup_w[0], cup_w[1], cup_w[2] + L_CUP, -180.0, 0.0, 39.125])
    size = CELL["tool"]["tool_marker_size_mm"]["value"]
    h = size / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
    tm = {}
    for role, mid in (("A", 49), ("B", 48)):
        cam = WorldCam(role)
        img = cv2.imread(f"{FIND}/{role}_raw.jpg")
        det = detect(img)
        if mid not in det:
            continue
        ok, rv, tv = cv2.solvePnP(obj, det[mid], cam.K, cam.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        Rm, _ = cv2.Rodrigues(rv)
        Pc = (Rm @ obj.T).T + tv.reshape(1, 3)
        Pw = (cam.R.T @ (Pc - cam.t).T).T
        cw = Pw.mean(0)
        pf = Tf[:3, :3].T @ (cw - Tf[:3, 3])
        # where would it be at a nominal height (marker plane 57 mm below the flange)?  ray-plane intersection
        ray_c = np.linalg.solve(cam.K, [*det[mid].mean(0), 1.0])
        d = cam.R.T @ ray_c
        zpl = Tf[2, 3] - 57.0
        Pplane = cam.C + (zpl - cam.C[2]) / d[2] * d
        pf_plane = Tf[:3, :3].T @ (Pplane - Tf[:3, 3])
        tm[str(mid)] = {"camera": role, "centre_world_mm_pnp": np.round(cw, 2).tolist(),
                        "position_flange_mm_pnp": np.round(pf, 2).tolist(),
                        "range_mm": round(float(np.linalg.norm(cw - cam.C)), 1),
                        "position_flange_mm_if_57mm_below_flange": np.round(pf_plane, 2).tolist()}
        over = img.copy()
        poly(over, det[mid], (0, 0, 255), 2)
        q = cam.project([Tf[:3, 3], Tf[:3, :3] @ [0, 0, L_CUP] + Tf[:3, 3]])
        cv2.line(over, tuple(int(v) for v in q[0]), tuple(int(v) for v in q[1]), (255, 255, 0), 3, cv2.LINE_AA)
        ring = [Tf[:3, :3] @ [21 * math.cos(a), 21 * math.sin(a), L_CUP] + Tf[:3, 3] for a in np.linspace(0, 2 * math.pi, 37)]
        poly(over, cam.project(ring), (255, 255, 0), 2)
        cv2.putText(over, f"cam {role}: model flange->cup (cyan) at the arm's readback pose; tool marker {mid} detected (red)",
                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 3)
        cv2.imwrite(os.path.join(OUT, f"toolcheck_{role}.png"), over)
    if "48" in tm and "49" in tm:
        mid_f = (np.array(tm["48"]["position_flange_mm_pnp"]) + np.array(tm["49"]["position_flange_mm_pnp"])) / 2
        mid_p = (np.array(tm["48"]["position_flange_mm_if_57mm_below_flange"]) +
                 np.array(tm["49"]["position_flange_mm_if_57mm_below_flange"])) / 2
        tm["midpoint_flange_xy_mm_pnp"] = np.round(mid_f[:2], 2).tolist()
        tm["midpoint_flange_xy_mm_plane"] = np.round(mid_p[:2], 2).tolist()
        tm["separation_mm_pnp"] = round(float(np.linalg.norm(np.array(tm["48"]["position_flange_mm_pnp"]) -
                                                             np.array(tm["49"]["position_flange_mm_pnp"]))), 2)
        tm["note"] = ("if the cup is on the flange axis, the servo's 'cup = midpoint of 48/49' is off by the midpoint xy "
                      "(fresh frames, arm still). Single-marker PnP depth is uncertain by several mm; the '57 mm below "
                      "flange' variant intersects the pixel ray with an assumed marker plane instead.")
    report["tool_markers_static_find_105346"] = tm
    report["usd_camera_check"] = usd_check(markers)
    with open(os.path.join(OUT, "validation_report.json"), "w") as f:
        json.dump(report, f, indent=1)
    for r in ("A", "B"):
        c = report["cameras"][r]
        print(f"{r}: {c['n_sheet_markers_detected']} markers, WORLD-model reprojection RMS {c['reproj_rms_px']} px "
              f"(max {c['reproj_max_px']}), poses.json said {c['poses_json_rms_px']}; robot-touch check "
              f"{c['robot_touch_check']['rms_px']} px; base origin at {c['robot_base_origin_px']}")
    print(json.dumps(tm, indent=1))
    print("USD camera check:", report["usd_camera_check"])


if __name__ == "__main__":
    main()
