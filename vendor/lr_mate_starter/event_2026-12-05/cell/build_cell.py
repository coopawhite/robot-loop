"""Build the measured, simulation-ready description of the LR Mate 200iC/5L cell (5 Dec 2026).

Reads (never writes) the Dell snapshot and robot_lab, and writes into this folder:
  cell_measured.json        single source of truth (mm, FANUC WORLD frame, Z up)
  urdf/lrmate200ic5l_cell.urdf (+ meshes/)  robot + fixed cell frames at the measured poses
  usd/cell.usda             cameras, sheet, plate and frames for Isaac Sim (metres, Z up)
  fk_check.json             URDF forward kinematics at the PR[21] joints and at the logged joints

Run:  python3 build_cell.py      (then validate_cameras.py and analyse_logs.py)
"""
from __future__ import annotations

import json
import math
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from datetime import datetime

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SNAP = "/home/claude/handover/dell_snapshot_20261205"
LAB = "/home/claude/robot_lab"
SRC_URDF = "/tmp/isaac_export/urdf/lrmate200ic5l_suction.urdf"

# ------------------------------------------------------------------ constants (with where they come from)
FLANGE_TO_CUP_MM = 250.283          # config/hackathon_cell.json controller_limits.touch.real_z_offset_mm
PLATE_TOP_Z = -330.0                 # FANUC world origin is 330 mm above the J1 mounting face (lab/kinematics.py)
SHEET_THICK = 5.0                    # stated (5 mm board)
SHEET_W, SHEET_H = 420.0, 297.0      # realcam/sheet.py
MARKER_MM, PITCH = 25.0, 65.0
TOOL_MARKER_MM = 22.5                # realcam_ref/SHEET.md (22.5 mm pattern on 30 mm plates)
USD_H_APERTURE_MM = 20.955           # USD / Isaac default horizontal aperture; only the ratio to focal length matters


def tag(value, t, source, **extra):
    d = {"value": value, "tag": t, "source": source}
    d.update(extra)
    return d


def rnd(a, n=4):
    if isinstance(a, np.ndarray):
        a = a.tolist()
    if isinstance(a, (list, tuple)):
        return [rnd(v, n) for v in a]
    if isinstance(a, float):
        return round(a, n)
    return a


# ------------------------------------------------------------------ maths
def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def wpr(w, p, r):
    """FANUC W,P,R degrees -> R = Rz(r) Ry(p) Rx(w)."""
    return rot_z(math.radians(r)) @ rot_y(math.radians(p)) @ rot_x(math.radians(w))


def to_wpr(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    w = math.atan2(R[2, 1], R[2, 2])
    r = math.atan2(R[1, 0], R[0, 0])
    return [math.degrees(w), math.degrees(p), math.degrees(r)]


def H(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def quat_wxyz(R):
    R = np.asarray(R, float)
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    if q[0] < 0:
        q = -q
    return (q / np.linalg.norm(q)).tolist()


def rpy_from_R(R):
    """URDF rpy (fixed-axis roll about X, then pitch Y, then yaw Z): R = Rz(y) Ry(p) Rx(r)."""
    return [math.radians(v) for v in to_wpr(R)]


def euler_xyz_usd(R):
    """USD xformOp:rotateXYZ angles (deg): R = Rz(c) Ry(b) Rx(a) -> same as FANUC WPR order."""
    return to_wpr(R)


# ------------------------------------------------------------------ sheet geometry (realcam/sheet.py)
def marker_tl(k):
    return 35.0 + PITCH * (k % 6), 38.5 + PITCH * (k // 6)


def marker_centre(k):
    return 47.5 + PITCH * (k % 6), 51.0 + PITCH * (k // 6)


def marker_corners(k):
    x, y = marker_tl(k)
    m = MARKER_MM
    return np.array([[x, y, 0], [x + m, y, 0], [x + m, y + m, 0], [x, y + m, 0]], float)


def load(p):
    with open(p) as f:
        return json.load(f)


def read_posreg(path):
    txt = open(path, encoding="latin-1").read()
    out = {}
    for m in re.finditer(r"\[1,(\d+)\] =\s+'[^']*'\s*\n\s*Group: 1\s+Config: ([^\n]+)\n\s*X:\s*(\S+)\s+Y:\s*(\S+)\s+Z:\s*(\S+)"
                         r"\s*\n\s*W:\s*(\S+)\s+P:\s*(\S+)\s+R:\s*(\S+)", txt):
        out[int(m.group(1))] = {"config": m.group(2).strip(), "xyzwpr": [float(m.group(i)) for i in range(3, 9)]}
    return out


# ------------------------------------------------------------------ URDF FK (parsed from the file, independent of lab/kinematics.py)
def urdf_chain(path):
    root = ET.parse(path).getroot()
    joints = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0").split() if o is not None else [0, 0, 0])]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0").split() if o is not None else [0, 0, 0])]
        ax = j.find("axis")
        axis = [float(v) for v in ax.get("xyz").split()] if ax is not None else None
        joints[j.find("child").get("link")] = {"name": j.get("name"), "type": j.get("type"),
                                                "parent": j.find("parent").get("link"), "xyz": xyz, "rpy": rpy,
                                                "axis": axis}
    return joints


def axis_angle(axis, a):
    k = np.asarray(axis, float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def urdf_fk(joints, link, q_rad: dict):
    """4x4 of link in the URDF root frame (metres)."""
    chain = []
    cur = link
    while cur in joints:
        chain.append(joints[cur])
        cur = joints[cur]["parent"]
    T = np.eye(4)
    for j in reversed(chain):
        r, p, y = j["rpy"]
        T = T @ H(rot_z(y) @ rot_y(p) @ rot_x(r), j["xyz"])
        if j["type"] in ("revolute", "continuous"):
            T = T @ H(axis_angle(j["axis"], q_rad.get(j["name"], 0.0)), [0, 0, 0])
    return T


# ------------------------------------------------------------------ main build
def main():
    poses = load(f"{SNAP}/realcam/poses.json")
    s2r = load(f"{SNAP}/realcam/sheet2robot.json")
    cams_cfg = load(f"{SNAP}/realcam/cams.json")
    settings = load(f"{SNAP}/realarm/settings.json")
    hc_lab = load(f"{LAB}/config/hackathon_cell.json")
    cell_lab = load(f"{LAB}/config/cell.json")
    posreg = read_posreg(f"{SNAP}/runs/POSREG.VA")
    pr21 = posreg[21]["xyzwpr"]
    pr20 = posreg.get(20, {}).get("xyzwpr")

    # ---- sheet -> world.  robot_xy = Rot(phi) @ [sx, -sy] + t ; robot z = z_surface - sz
    phi = math.radians(s2r["phi_deg"])
    c, s = math.cos(phi), math.sin(phi)
    M = np.array([[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]])       # det +1 (proper rotation)
    assert abs(np.linalg.det(M) - 1) < 1e-9
    z_surface = pr21[2] - FLANGE_TO_CUP_MM                                # -325.0
    Tws = np.array([s2r["t"][0], s2r["t"][1], z_surface])
    T_world_sheet = H(M, Tws)

    def s2w(p):
        return (M @ np.asarray(p, float).T).T + Tws

    # check against calib.Sheet2Robot.to_robot
    for k in (0, 5, 18, 23):
        sx, sy = marker_centre(k)
        xy = np.array([[c, -s], [s, c]]) @ np.array([sx, -sy]) + np.array(s2r["t"])
        assert np.allclose(s2w([sx, sy, 0])[:2], xy)

    markers = []
    for k in range(24):
        cw = s2w(marker_corners(k))
        markers.append({"id": k, "centre_sheet_mm": list(marker_centre(k)),
                        "centre_world_mm": rnd(s2w([*marker_centre(k), 0.0]), 3),
                        "corners_world_mm_TL_TR_BR_BL": rnd(cw, 3)})
    sheet_outline_w = s2w(np.array([[0, 0, 0], [SHEET_W, 0, 0], [SHEET_W, SHEET_H, 0], [0, SHEET_H, 0]], float))
    sheet_centre_w = s2w([SHEET_W / 2, SHEET_H / 2, 0])
    pr21_sheet = M.T @ (np.array([pr21[0], pr21[1], z_surface]) - Tws)

    # touched points vs fit (flange Z -> cup tip Z)
    touched = np.array(s2r["touched"], float)
    touched_cup = touched.copy()
    touched_cup[:, 2] -= FLANGE_TO_CUP_MM

    # ---- cameras
    cams = {}
    for role in ("A", "B"):
        p = poses[role]
        Rcs = np.array(p["R"], float)
        tcs = np.array(p["tvec"], float)
        Rcw = Rcs @ M.T                       # X_cam = Rcw X_world + tcw
        tcw = tcs - Rcw @ Tws
        Cw = -Rcw.T @ tcw
        assert np.allclose(Cw, s2w(p["C_sheet_mm"]), atol=1e-6)
        R_world_cv = Rcw.T                    # camera(OpenCV optical) -> world rotation
        R_world_usd = R_world_cv @ np.diag([1.0, -1.0, -1.0])
        fwd = R_world_cv[:, 2]
        lam = (z_surface - Cw[2]) / fwd[2]
        look = Cw + lam * fwd
        K = np.array(p["K"], float)
        Wd, Ht = p["size"]
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        focal = fx * USD_H_APERTURE_MM / Wd
        v_ap = USD_H_APERTURE_MM * Ht / Wd * (fx / fy)
        cams[role] = {
            "device": {"index": cams_cfg[role]["index"], "res": cams_cfg[role]["res"], "mjpg": cams_cfg[role]["mjpg"],
                       "rotate_deg": cams_cfg[role]["rotate"], "model": "Logitech C920-class webcam",
                       "focus": cams_cfg[role]["focus"], "tag": "MEASURED", "source": "realcam/cams.json"},
            "extrinsics": {
                "tag": "MEASURED", "source": f"realcam/poses.json (solvePnP IPPE + LM on 24 sheet markers, "
                                             f"{p['time']}) composed with realcam/sheet2robot.json and PR[21] Z",
                "caveat": "solved with ESTIMATED intrinsics: a wrong fx moves the camera along its axis (height); "
                          "projection onto the sheet plane stays right, points far above the sheet are less certain",
                "position_world_mm": rnd(Cw, 3),
                "R_world_from_cam_opencv": rnd(R_world_cv, 6),
                "quat_wxyz_world_from_cam_opencv": rnd(quat_wxyz(R_world_cv), 6),
                "R_cam_from_world": rnd(Rcw, 6),
                "t_cam_from_world_mm": rnd(tcw, 3),
                "T_world_from_cam_opencv_mm": rnd(H(R_world_cv, Cw), 6),
                "usd_camera": {
                    "convention": "USD/Isaac camera: looks down its -Z, +Y is image up, +X image right",
                    "position_world_m": rnd(Cw / 1000.0, 6),
                    "quat_wxyz_world_from_cam_usd": rnd(quat_wxyz(R_world_usd), 6),
                    "rotateXYZ_deg": rnd(euler_xyz_usd(R_world_usd), 4),
                    "T_world_from_cam_usd_m": rnd(H(R_world_usd, Cw / 1000.0), 6),
                },
                "look_at_on_sheet_world_mm": rnd(look, 2),
                "up_vector_world": rnd(-R_world_cv[:, 1], 6),
                "height_above_sheet_mm": round(float(Cw[2] - z_surface), 1),
                "look_down_deg": p["look_down_deg"],
                "dist_to_sheet_centre_mm": p["dist_to_sheet_centre_mm"],
                "locate_rms_px": p["rms_px"], "locate_rms_mm_est": p["rms_mm_est"], "n_markers": p["n_markers"],
            },
            "intrinsics": {
                "tag": "ESTIMATE", "source": "realcam/geometry.py c920_estimate (fx = fy = 1400 px at 1920 wide, centred, "
                                             "no distortion). NOT calibrated: run a checkerboard calibration.",
                "width": Wd, "height": Ht, "fx": fx, "fy": fy, "cx": cx, "cy": cy,
                "K": K.tolist(), "dist_k1k2p1p2k3": p["dist"],
                "hfov_deg": round(math.degrees(2 * math.atan(Wd / 2 / fx)), 3),
                "vfov_deg": round(math.degrees(2 * math.atan(Ht / 2 / fy)), 3),
                "dfov_deg": round(math.degrees(2 * math.atan(math.hypot(Wd, Ht) / 2 / fx)), 3),
                "datasheet_dfov_deg": 78.0,
                "usd": {"focalLength_mm": round(focal, 4), "horizontalAperture_mm": USD_H_APERTURE_MM,
                        "verticalAperture_mm": round(v_ap, 4),
                        "horizontalApertureOffset_mm": round((cx - Wd / 2) * USD_H_APERTURE_MM / Wd, 4),
                        "verticalApertureOffset_mm": round((cy - Ht / 2) * USD_H_APERTURE_MM / Wd, 4),
                        "clippingRange_m": [0.01, 10.0],
                        "note": "focalLength = fx * horizontalAperture / width; render at 1920x1080 (or any 16:9 size)"},
                "mujoco": {"fovy_deg": round(math.degrees(2 * math.atan(Ht / 2 / fy)), 3)},
                "pybullet": {"fov_deg (vertical)": round(math.degrees(2 * math.atan(Ht / 2 / fy)), 3),
                             "aspect": round(Wd / Ht, 6)},
                "randomise": {"fx_fy_px": [1330, 1470], "cx_px": [940, 980], "cy_px": [520, 560],
                              "k1": [-0.1, 0.1], "note": "see noise_model.json"},
            },
        }

    # wrist camera: GUESS only
    T_flange_wrist_target = np.array([0.0, 0.0, FLANGE_TO_CUP_MM + 35.0])
    wrist_pos_f = np.array([0.0, 60.0, 60.0])
    zc = T_flange_wrist_target - wrist_pos_f
    zc /= np.linalg.norm(zc)
    xc = np.array([1.0, 0.0, 0.0]) - zc * zc[0]
    xc /= np.linalg.norm(xc)
    yc = np.cross(zc, xc)
    R_f_wrist = np.c_[xc, yc, zc]
    cams["wrist"] = {
        "device": {"index": cams_cfg["wrist"]["index"], "res": cams_cfg["wrist"]["res"], "mjpg": True,
                   "rotate_deg": cams_cfg["wrist"]["rotate"], "tag": "MEASURED", "source": "realcam/cams.json"},
        "extrinsics": {"tag": "GUESS", "source": "no wrist calibration exists. Logged wrist_sample pixels (u ~ 957..992, "
                                               "v ~ 514..548 at a 95 mm hover with the cup roughly over the cube) say the "
                                               "optical axis passes close to the point under the cup. Mount offset invented.",
                       "frame": "flange (tool0: Z out of the flange face, X/Y as the FANUC faceplate)",
                       "position_flange_mm": wrist_pos_f.tolist(),
                       "R_flange_from_cam_opencv": rnd(R_f_wrist, 6),
                       "looks_at_flange_mm": T_flange_wrist_target.tolist(),
                       "image_rotated_180_in_software": True},
        "intrinsics": {"tag": "ESTIMATE", "width": 1920, "height": 1080, "fx": 1400.0, "fy": 1400.0, "cx": 960.0,
                       "cy": 540.0, "dist_k1k2p1p2k3": [0.0] * 5},
    }

    # ---- tool
    tool = {
        "tool1_is_flange": tag(True, "MEASURED", "PR[21] and curpos read Z -74.717 with the cup tip on the sheet; "
                                                 "config/hackathon_cell.json real_z_offset_status (5 Dec 01:55)"),
        "flange_to_cup_tip_mm": tag([0.0, 0.0, FLANGE_TO_CUP_MM], "INFERRED",
                                    "PR[21].Z (-74.717, MEASURED) minus the sheet surface Z (-325, INFERRED = plate -330 + 5 mm "
                                    "board). The brief said 245 mm; the true length is not measured directly. x/y offset "
                                    "assumed 0 (NOT measured: see tool markers / servo bias)."),
        "cup": {"lip_diameter_mm": tag(42.0, "MEASURED", "stated by the owner; config cup42"),
                "type": tag("bellows/flat cup on a stem, Schmalz SEAC ejector", "MEASURED", "owner"),
                "plunger_compliance_mm": tag(35.0, "GUESS", "docs/ANTIOCH_LRMATE.md suction model (plunger 35 mm)")},
        "tool_markers": None,   # filled by analyse_logs.py output if present
        "tool_marker_size_mm": tag(TOOL_MARKER_MM, "MEASURED", "realcam_ref/SHEET.md (22.5 mm pattern on 30 mm plates)"),
    }
    tool["flange_to_cup_tip_mm"]["check"] = (f"mean of the 7 sheet2robot touches is flange Z {s2r['plate_z']} -> cup length "
                                             f"{round(s2r['plate_z'] - z_surface, 3)} mm if the sheet is at -325 "
                                             f"(0.4 mm from PR[21]'s value; cup squash differs per touch)")

    # ---- robot
    robot = {
        "model": "FANUC LR Mate 200iC/5L, R-30iA controller",
        "world_frame": "FANUC WORLD (user frame 0): origin on the J1 axis at J2 height, X forward, Z up, mm",
        "base_mount_face_in_world_mm": tag([0.0, 0.0, -330.0], "INFERRED",
                                           "lab/kinematics.py BASE_TO_J2_HEIGHT 330 (ROS-Industrial / FANUC B-82584EN); the "
                                           "URDF base_link origin is the mounting face"),
        "base_link_pose_in_world": {"xyz_mm": [0.0, 0.0, -330.0], "rpy_deg": [0, 0, 0], "tag": "INFERRED",
                                    "source": "as above; robot yaw on the plate is irrelevant because WORLD is the robot's own frame"},
        "dh_mm": {"base_to_J2": 330.0, "a1": 75.0, "a2": 400.0, "a3": 75.0, "d4": 410.0, "d6": 80.0,
                  "tag": "INFERRED", "source": "lab/kinematics.py (ROS-Industrial lrmate200ic5l macro), reach test 1 Dec"},
        "joint_convention": "pendant J3 is the forearm angle from horizontal: urdf_j3 = pendant_J3 + pendant_J2",
        "joint_limits_urdf_deg": [[-170, 170], [-90, 140], [-148, 230], [-190, 190], [-120, 120], [-360, 360]],
        "max_joint_speed_deg_s": [270, 270, 270, 450, 450, 720],
        "repeatability_mm": tag(0.02, "GUESS", "FANUC datasheet figure for the LR Mate 200iC family (+-0.02 mm)"),
        "readback_error_mm": tag({"max": 0.001, "typical": 0.0}, "MEASURED",
                                 "realarm logs 5 Dec: commanded vs /KCL curpos after FINE moves"),
        "urdf": "urdf/lrmate200ic5l_cell.urdf",
    }

    # ---- plate
    plate = {
        "top_z_mm": tag(PLATE_TOP_Z, "INFERRED", "robot mounted on the plate: mounting face = WORLD Z -330 (lab/kinematics.py)"),
        "extent_xy_mm": tag({"x": [cell_lab["plate"]["x_min"], cell_lab["plate"]["x_max"]],
                             "y": [cell_lab["plate"]["y_min"], cell_lab["plate"]["y_max"]]}, "INFERRED",
                            "config/cell.json plate (from one photo)"),
        "thickness_mm": tag(cell_lab["plate"]["thickness"], "GUESS", "config/cell.json"),
        "material": tag("aluminium plate on an orange-tube cart", "MEASURED", "owner"),
        "work_board_extension_x_min_mm": tag(hc_lab["plate_extension"]["x_min"], "GUESS", "config/hackathon_cell.json plate_extension"),
    }

    # ---- sheet
    sheet = {
        "size_mm": tag([SHEET_W, SHEET_H, SHEET_THICK], "MEASURED", "A3 print (realcam/sheet.py); 5 mm board stated by the owner"),
        "aruco": {"dict": "DICT_4X4_50", "ids": "0..23", "marker_mm": MARKER_MM, "pitch_mm": PITCH,
                  "first_marker_tl_mm": [35.0, 38.5], "tag": "MEASURED", "source": "realcam/sheet.py, realcam_ref/SHEET.md"},
        "frame_convention": "sheet frame: origin top-left corner (arrow edge, ids 0..5), +x along ids 0->5, +y DOWN the "
                            "sheet towards ids 18..23, +z INTO the board (a point h mm above the sheet has z = -h)",
        "surface_z_world_mm": tag(round(z_surface, 3), "INFERRED",
                                  "PR[21] cup tip on the sheet; = plate top -330 + 5 mm board by the kit's definition"),
        "sheet2robot": tag({"phi_deg": s2r["phi_deg"], "t_mm": s2r["t"], "formula": "robot_xy = Rot(phi) @ [sx, -sy] + t"},
                           "MEASURED", f"realcam/sheet2robot.json: {s2r['n_points']} touches, rms {s2r['rms_mm']} mm, "
                                       f"max {s2r['max_mm']} mm, scale robot/sheet {s2r['scale_robot_over_sheet']}, "
                                       f"tilt {s2r['tilt_mm_per_100mm']} mm/100 mm, Z spread {s2r['z_spread_mm']} mm"),
        "T_world_from_sheet_mm": rnd(T_world_sheet, 6),
        "quat_wxyz_world_from_sheet": rnd(quat_wxyz(M), 6),
        "outline_world_mm_TL_TR_BR_BL": rnd(sheet_outline_w, 3),
        "centre_world_mm": rnd(sheet_centre_w, 3),
        "markers": markers,
        "touched_points": {"tag": "MEASURED", "source": "realcam/sheet2robot.json touched (flange Z converted to cup tip)",
                           "ids": s2r["ids"], "cup_tip_world_mm": rnd(touched_cup, 3),
                           "residuals_mm": s2r["residuals_mm"]},
    }

    # ---- PR[21]
    pr = {
        "xyzwpr_flange": tag(pr21, "MEASURED", "runs/POSREG.VA (read off the controller 5 Dec), tool 1 = flange, frame 0, "
                                               f"config {posreg[21]['config']}"),
        "cup_tip_world_mm": tag([pr21[0], pr21[1], round(z_surface, 3)], "INFERRED", "flange Z - 250.283"),
        "position_on_sheet_mm": tag(rnd(pr21_sheet[:2], 2), "INFERRED",
                                    "inverse sheet2robot. NOTE: the A3 centre is (210, 148.5); PR[21] is 33.7 mm further "
                                    "down the sheet, on the row-2 marker line between ids 14 and 15"),
        "orientation_note": "W -180, P 0, R 39.125: cup straight down, flange yawed 39.125 deg; TOUCH2 keeps this "
                            "orientation and adds R[15] to R",
        "pr20_last": tag(pr20, "MEASURED", "POSREG.VA PR[20] = last TOUCH target at file time (not a cell constant)"),
    }

    # ---- TOUCH2 / motion
    touch2 = {
        "program": tag("TOUCH2 (40 lines, read back)", "MEASURED", "runs/TOUCH2.LS (/MD/TOUCH2.LS, 4 Dec 23:12)"),
        "handshake": "laptop writes R[11] X, R[12] Y, R[13] height above PR[21].Z, R[14] cup (0 off, 1 suck, 2 release), "
                     "R[15] yaw added to PR[21].R, then R[10]=1; robot answers R[10]=2 done or 9 refused",
        "envelope_flange_frame": tag({"x_mm": [-505, 105], "y_mm": [185, 695], "r13_mm_above_pr21": [0, 150],
                                      "r15_deg": [-90, 90], "r14": [0, 2]}, "MEASURED", "TOUCH2.LS lines 4-13"),
        "envelope_cup_tip_world_mm": {"x": [-505, 105], "y": [185, 695], "z": [round(z_surface, 3), round(z_surface + 150, 3)],
                                      "tag": "INFERRED", "source": "TOUCH2 box with PR[21].Z = sheet surface"},
        "orientation": "fixed W -180 P 0, R = 39.125 + R[15]",
        "move": tag({"type": "L (linear)", "speed_mm_s": 100, "termination": "FINE"}, "MEASURED", "TOUCH2.LS line 19"),
        "suction_io": tag({"suck": "RO[3]=ON, RO[2]=OFF, WAIT 0.30 s", "release": "RO[3]=OFF, RO[2]=ON (blow-off), WAIT 0.30 s, RO[2]=OFF",
                           "off": "RO[3]=OFF, RO[2]=OFF"}, "MEASURED", "TOUCH2.LS lines 20-34"),
    }
    sp = settings["speed"]
    motion = {
        "t1_limit_mm_s": tag(sp["t1_limit_mm_s"], "MEASURED", "FANUC T1 mode cap; realarm/settings.json"),
        "programmed_speed_mm_s": tag(100, "MEASURED", "TOUCH2 L ... 100mm/sec FINE"),
        "pendant_override_pct": tag([10, 25], "MEASURED", "run sheets: 10 % first run, never above 25 %"),
        "planner_speed_pct": tag({"max": sp["max_speed_pct"], "contact": sp["contact_speed_pct"],
                                  "default": sp["default_speed_pct"]}, "MEASURED", "realarm/settings.json (plan-side only; "
                                                                                   "the real speed is TOUCH's 100 mm/s x override)"),
        "pick": tag(settings["pick"], "MEASURED", "realarm/settings.json pick"),
        "dwell_s": tag({"laptop_wait_after_suck": 0.1, "laptop_wait_after_release": 0.1,
                        "touch2_wait_after_RO_change": 0.30},
                       "MEASURED", "realarm logs 5 Dec ('wait' 0.1 s after cup_v2_merged) and TOUCH2.LS WAIT .30; "
                                   "settings.json still lists 0.4 / 0.3 s (older plans)"),
        "hover_height_mm_above_sheet": tag(95.4, "MEASURED", "realcam pick plans 5 Dec (R[13] 95.4 for 60 mm cubes)"),
        "contact_height_mm_above_sheet": tag(45.4, "MEASURED", "R[13] 45.4 (60 mm cube top at 60, so 14.6 mm press into "
                                                                "the cup's compliance)"),
        "move_time_model": None,   # filled by analyse_logs.py
        "wrist_singularity_refuse_deg": tag(settings["wrist"]["problem_deg"], "MEASURED", "realarm/settings.json wrist"),
    }
    suction = {
        "io": tag({"suction": "RO[3]", "blow_off": "RO[2]"}, "MEASURED", "TOUCH2.LS; settings.json status_5dec"),
        "ejector": tag("Schmalz SEAC", "MEASURED", "owner"),
        "vacuum_kpa": tag(hc_lab["suction"]["vacuum_kpa"], "GUESS", "config/hackathon_cell.json suction"),
        "effective_diameter_ratio": tag(hc_lab["suction"]["effective_diameter_ratio"], "GUESS", "config/hackathon_cell.json"),
        "lip_friction": tag(hc_lab["suction"]["lip_friction"], "GUESS", "config/hackathon_cell.json"),
        "hold_force_N_at_50kPa": tag(round(50e3 * math.pi * (0.8 * 0.021) ** 2, 1), "GUESS", "vacuum x effective area"),
        "seal_build_time_s": tag([0.1, 0.4], "GUESS", "SEAC-class ejector on a 42 mm cup; TOUCH2 waits 0.30 s anyway"),
        "release": "blow-off pulse 0.30 s (RO[2]) then off",
        "behaviour_for_sim": "attach (fixed joint) when vacuum on AND lip within ~3 mm of a flat face AND tilt < ~15 deg; "
                             "detach on release; the 2 real picks of 5 Dec (60 mm PLA cubes, 02:09 and 02:17 runs) held "
                             "without drops",
    }
    objects = {"cubes_real_5dec": tag({"size_mm": 60.0, "colours": ["green", "orange"], "find_height_mm": 60.4},
                                      "MEASURED", "find_20261205_105346/find.json (set 'real')")}

    open_items = [
        "Camera intrinsics (fx, fy, cx, cy, distortion) for A, B and wrist: checkerboard calibration (currently ESTIMATE fx 1400).",
        "Flange -> cup tip length and x/y offset (4-point TCP on the pendant). 250.283 mm assumes the sheet is at -325.",
        "Plate top Z and board thickness under the sheet (touch the bare plate with the cup: expect flange Z ~ -79.7).",
        "Re-touch sheet2robot (max residual 2.2 mm > 2 mm warning; scale 0.996 suggests a 0.4 % print or touch error).",
        "Tool markers 48/49 position on the bar relative to the cup axis (calipers): the servo's 6-10 mm bias lives here.",
        "Camera frame latency (buffered MJPG frames): one-move-stale images were used by the servo on 5 Dec.",
        "Wrist camera mount pose (only a GUESS here).",
        "Plate extent and cart/pole geometry (only from one photo).",
        "Vacuum level and seal time with the SEAC (a gauge on the cup line).",
        "PR[21] sits 33.7 mm off the A3 centre in sheet +y: confirm which point was intended.",
    ]

    # ---- frames list for URDF / USD
    T_flange_cup = H(np.eye(3), [0, 0, FLANGE_TO_CUP_MM])
    out = {
        "_meta": {
            "title": "LR Mate 200iC/5L cell, measured description (single source of truth)",
            "generated": datetime.now().strftime("%Y-%m-%d %H:%M"),
            "generator": "build_cell.py",
            "units": "mm and degrees unless a key says _m or _rad; quaternions are w, x, y, z",
            "world": "FANUC WORLD frame (robot user frame 0), Z up. URDF/USD use metres.",
            "tags": {"MEASURED": "read off the real cell / controller / real images on 4-5 Dec",
                     "INFERRED": "computed from measured values plus a stated assumption",
                     "ESTIMATE": "a datasheet-style default that has not been measured",
                     "GUESS": "placeholder, replace when measured"},
            "snapshot": SNAP,
            "camera_pose_time": poses["A"]["time"],
        },
        "frames": {
            "world": "FANUC WORLD: origin on J1 axis at J2 height; plate top at Z -330; sheet surface at Z -325",
            "base_link": "URDF root, robot mounting face, = world translated (0, 0, -330)",
            "flange": "tool0 (ROS-Industrial): Z out of the flange face. FANUC tool 1 on this controller = flange",
            "cup_tip": "flange + (0, 0, 250.283) in flange axes; with W -180 P 0 the cup points to world -Z",
            "sheet": "x along ids 0->5, y down the sheet, z into the board; world = M @ sheet + t (M proper rotation)",
            "cam_*_optical": "OpenCV: +Z forward, +X right, +Y down (image rows)",
            "cam_*_usd": "USD/Isaac: -Z forward, +X right, +Y up",
        },
        "robot": robot, "plate": plate, "sheet": sheet, "pr21": pr, "tool": tool, "cameras": cams,
        "touch2": touch2, "motion": motion, "suction": suction, "objects": objects,
        "inconsistencies": [],
        "open_measurements": open_items,
    }

    # tool markers from the log analysis (if analyse_logs.py has run)
    nm_path = os.path.join(HERE, "noise_model.json")
    if os.path.exists(nm_path):
        nm = load(nm_path)
        tm = nm.get("derived_tool_markers")
        if tm:
            tool["tool_markers"] = tm
        mt = nm.get("robot", {}).get("move_time_model")
        if mt:
            motion["move_time_model"] = mt

    # ---- inconsistencies found while building
    hc_snap = load(f"{SNAP}/config/hackathon_cell.json")
    tsnap = hc_snap["controller_limits"]["touch"]
    if "real_z_offset_mm" not in tsnap:
        out["inconsistencies"].append(
            "The Dell snapshot's config/hackathon_cell.json is the OLD 4 Dec file (layout front_pr21, TOUCH box X 250..850, "
            "no real_z_offset_mm, pr21_mm 495/4). The 5 Dec runs logged PR21 Z -325 and the TOUCH2 box, so the Dell ran "
            "with the newer robot_lab file; the snapshot copy is stale. Used robot_lab/config/hackathon_cell.json.")
    out["inconsistencies"].append(
        "PR[21] is described as 'cup tip on the sheet centre', but through sheet2robot it is at sheet (210.3, 182.2): "
        "the A3 centre is (210, 148.5), so PR[21] is 33.7 mm down the sheet (robot +Y).")
    out["inconsistencies"].append(
        "Run sheets say 'the laptop assumes the cup tip is 245 mm from the flange ... UTOOL must be the cup tip', but "
        "tool 1 is the flange and the real link adds 250.283 mm (config). The 245 mm text is stale.")
    out["inconsistencies"].append(
        "realarm/settings.json pick dwell 0.4 s / release 0.3 s, but today's runs waited 0.1 s on the laptop (plus "
        "TOUCH2's own WAIT 0.30 s after each RO change).")
    out["inconsistencies"].append(
        "realarm 'send' log records after a servo shift print the PLANNED R[11]/R[12] (e.g. -68.0 / 426.0) while the "
        "target and readback are the shifted values: a logging slip, the robot did go to the shifted point.")
    out["inconsistencies"].append(
        "/tmp URDF cup_tip is 140 mm from tool0 (old GUESS) and config/cell.json tool.cup_offset_z is 140; hackathon "
        "brief 245; measured-by-definition 250.283. The cell URDF here uses 250.283.")

    out["inconsistencies"].append(
        "config/cell.json cam_a GUESS sits at X -450 and cam_b at X +100; the measured pole camera A is at X +44.7 and B at "
        "X -421 (both at Y ~720, ~0.79 m above the sheet). Old sims had A and B on the wrong sides: use these poses.")
    vr = os.path.join(HERE, "validation", "validation_report.json")
    if os.path.exists(vr):
        v = load(vr)
        out["validation"] = {r: {"reproj_rms_px": v["cameras"][r]["reproj_rms_px"], "reproj_max_px": v["cameras"][r]["reproj_max_px"],
                                 "robot_touch_rms_px": v["cameras"][r]["robot_touch_check"]["rms_px"]} for r in ("A", "B")}
        out["validation"]["usd_vs_opencv_max_px"] = {r: v.get("usd_camera_check", {}).get(r, {}).get("max_px_diff_usd_vs_opencv")
                                                     for r in ("A", "B")}
        out["validation"]["source"] = "validate_cameras.py on locate_20261205_104804 real images (see validation/)"

    # ---- URDF
    write_urdf(out, T_world_sheet, cams, R_f_wrist, wrist_pos_f, tool)
    fk = fk_check(pr21)
    out["robot"]["fk_check"] = fk["summary"]

    with open(os.path.join(HERE, "cell_measured.json"), "w") as f:
        json.dump(out, f, indent=1)
    with open(os.path.join(HERE, "fk_check.json"), "w") as f:
        json.dump(fk, f, indent=1)
    write_usda(out, T_world_sheet)
    print("wrote cell_measured.json, urdf/, usd/, fk_check.json")
    print("FK:", json.dumps(fk["summary"], indent=1))


def origin_xml(T_mm):
    xyz = T_mm[:3, 3] / 1000.0
    rpy = rpy_from_R(T_mm[:3, :3])
    return f'<origin xyz="{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}" rpy="{rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}"/>'


def write_urdf(cell, T_world_sheet, cams, R_f_wrist, wrist_pos_f, tool):
    d = os.path.join(HERE, "urdf")
    os.makedirs(os.path.join(d, "meshes"), exist_ok=True)
    for fn in os.listdir(os.path.join(os.path.dirname(SRC_URDF), "meshes")):
        shutil.copy2(os.path.join(os.path.dirname(SRC_URDF), "meshes", fn), os.path.join(d, "meshes", fn))
    src = open(SRC_URDF).read()
    # drop the old suction tool and cup tip (140 mm GUESS); keep the arm, flange and tool0
    body = src.split('<link name="suction_tool">')[0]
    body = body.replace('<robot name="lrmate200ic5l">', '<robot name="lrmate200ic5l_cell">\n  <!-- MuJoCo reads this; other URDF parsers ignore it -->\n'
                        '  <mujoco><compiler balanceinertia="true" discardvisual="false" fusestatic="false"/></mujoco>')
    L = FLANGE_TO_CUP_MM / 1000.0
    stem_len = L - 0.030
    parts = [body.rstrip()]
    parts.append(f"""
  <!-- ===== cell additions (build_cell.py, {datetime.now():%Y-%m-%d}); values from cell_measured.json ===== -->
  <material name="grey"><color rgba="0.6 0.6 0.62 1"/></material>
  <material name="white"><color rgba="0.95 0.95 0.95 1"/></material>
  <material name="black"><color rgba="0.05 0.05 0.05 1"/></material>
  <!-- suction tool: stem + 42 mm cup, cup tip 250.283 mm from the flange (INFERRED); stem diameter GUESS -->
  <link name="suction_tool">
    <visual><origin xyz="0 0 {stem_len / 2:.6f}"/><geometry><cylinder radius="0.008" length="{stem_len:.6f}"/></geometry><material name="dark"/></visual>
    <visual><origin xyz="0 0 {L - 0.015:.6f}"/><geometry><cylinder radius="0.021" length="0.030"/></geometry><material name="black"/></visual>
    <collision><origin xyz="0 0 {L - 0.015:.6f}"/><geometry><cylinder radius="0.021" length="0.030"/></geometry></collision>
    <inertial><mass value="0.45"/><origin xyz="0 0 0.08"/><inertia ixx="0.002" iyy="0.002" izz="0.0002" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <joint name="tool0-suction_tool" type="fixed"><parent link="tool0"/><child link="suction_tool"/><origin xyz="0 0 0"/></joint>
  <link name="cup_tip"/>
  <joint name="tool0-cup_tip" type="fixed"><parent link="tool0"/><child link="cup_tip"/><origin xyz="0 0 {L:.6f}" rpy="0 0 0"/></joint>""")
    tm = tool.get("tool_markers")
    if tm:
        for mid in ("48", "49"):
            p = np.array(tm["markers"][mid]["position_flange_mm"]["value"], float) / 1000.0
            parts.append(f"""  <link name="tool_marker_{mid}"><visual><geometry><box size="0.030 0.030 0.002"/></geometry><material name="white"/></visual></link>
  <joint name="tool0-tool_marker_{mid}" type="fixed"><parent link="tool0"/><child link="tool_marker_{mid}"/><origin xyz="{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}" rpy="0 0 0"/></joint>""")
    Tw = H(R_f_wrist, wrist_pos_f)
    parts.append(f"""  <!-- wrist camera: GUESS pose (no calibration) -->
  <link name="wrist_cam_optical"/>
  <joint name="tool0-wrist_cam_optical" type="fixed"><parent link="tool0"/><child link="wrist_cam_optical"/>{origin_xml(Tw)}</joint>
  <!-- FANUC WORLD frame: 330 mm above the mounting face (INFERRED) -->
  <link name="fanuc_world"/>
  <joint name="base_link-fanuc_world" type="fixed"><parent link="base_link"/><child link="fanuc_world"/><origin xyz="0 0 0.33" rpy="0 0 0"/></joint>
  <!-- plate (top at world Z -330, i.e. the base_link origin plane), extent INFERRED from one photo, thickness GUESS -->
  <link name="plate">
    <visual><origin xyz="{(-450 + 100) / 2000:.4f} {(-120 + 690) / 2000:.4f} -0.005"/><geometry><box size="0.550 0.810 0.010"/></geometry><material name="grey"/></visual>
    <collision><origin xyz="{(-450 + 100) / 2000:.4f} {(-120 + 690) / 2000:.4f} -0.005"/><geometry><box size="0.550 0.810 0.010"/></geometry></collision>
  </link>
  <joint name="fanuc_world-plate" type="fixed"><parent link="fanuc_world"/><child link="plate"/><origin xyz="0 0 -0.33" rpy="0 0 0"/></joint>
  <!-- calibration sheet frame (sheet convention: x along ids 0->5, y down the sheet, z INTO the board), MEASURED -->
  <link name="sheet">
    <visual><origin xyz="0.210 0.1485 0.0025"/><geometry><box size="0.420 0.297 0.005"/></geometry><material name="white"/></visual>
    <collision><origin xyz="0.210 0.1485 0.0025"/><geometry><box size="0.420 0.297 0.005"/></geometry></collision>
  </link>
  <joint name="fanuc_world-sheet" type="fixed"><parent link="fanuc_world"/><child link="sheet"/>{origin_xml(T_world_sheet)}</joint>
  <link name="pr21_cup_tip"/>
  <joint name="fanuc_world-pr21_cup_tip" type="fixed"><parent link="fanuc_world"/><child link="pr21_cup_tip"/><origin xyz="{cell['pr21']['cup_tip_world_mm']['value'][0] / 1000:.6f} {cell['pr21']['cup_tip_world_mm']['value'][1] / 1000:.6f} {cell['pr21']['cup_tip_world_mm']['value'][2] / 1000:.6f}" rpy="{math.pi:.6f} 0 {math.radians(39.125):.6f}"/></joint>""")
    for role in ("A", "B"):
        e = cams[role]["extrinsics"]
        T = np.array(e["T_world_from_cam_opencv_mm"], float)
        n = role.lower()
        parts.append(f"""  <!-- pole camera {role}: OpenCV optical frame (+Z forward, +Y down), MEASURED {cell['_meta']['camera_pose_time']} -->
  <link name="cam_{n}_optical"/>
  <joint name="fanuc_world-cam_{n}_optical" type="fixed"><parent link="fanuc_world"/><child link="cam_{n}_optical"/>{origin_xml(T)}</joint>
  <link name="cam_{n}_usd"/>
  <joint name="cam_{n}_optical-cam_{n}_usd" type="fixed"><parent link="cam_{n}_optical"/><child link="cam_{n}_usd"/><origin xyz="0 0 0" rpy="{math.pi:.6f} 0 0"/></joint>""")
    parts.append("</robot>\n")
    with open(os.path.join(d, "lrmate200ic5l_cell.urdf"), "w") as f:
        f.write("\n".join(parts))


def fk_check(pr21):
    """IK of PR[21] with lab/kinematics.py (read only), then FK through the cell URDF parsed independently."""
    sys.path.insert(0, LAB)
    from lab import kinematics as K  # noqa: E402
    joints = urdf_chain(os.path.join(HERE, "urdf", "lrmate200ic5l_cell.urdf"))
    T_pr21 = H(wpr(*pr21[3:]), pr21[:3])
    sols = K.ik_all(T_pr21)
    res = {"pr21_flange": pr21, "solutions": []}
    names = [f"joint_{i}" for i in range(1, 7)]
    best = None
    for q in sols:
        q = np.asarray(q, float)
        qr = {n: math.radians(v) for n, v in zip(names, q)}
        Tf = urdf_fk(joints, "tool0", qr)
        Tc = urdf_fk(joints, "cup_tip", qr)
        Tw = urdf_fk(joints, "fanuc_world", {})
        Tf_w = np.linalg.inv(Tw) @ Tf
        Tc_w = np.linalg.inv(Tw) @ Tc
        pf = Tf_w[:3, 3] * 1000
        pc = Tc_w[:3, 3] * 1000
        rec = {"q_urdf_deg": rnd(q, 3), "q_pendant_deg": rnd(K.urdf_to_pendant(q), 3),
               "flange_fk_mm": rnd(pf, 3), "flange_err_mm": round(float(np.linalg.norm(pf - pr21[:3])), 4),
               "flange_wpr_fk": rnd(to_wpr(Tf_w[:3, :3]), 3), "cup_tip_fk_mm": rnd(pc, 3)}
        res["solutions"].append(rec)
        # pick the branch the real arm uses (config N U T; logged joints have J6 = R - J1, J4 = 0, J5 ~ -30)
        j1 = math.degrees(math.atan2(pr21[1], pr21[0]))
        ref = np.array([j1, 15.0, -60.0, 0.0, -30.0, pr21[5] - j1])
        qp = np.asarray(K.urdf_to_pendant(q), float)
        rec["_score"] = float(np.abs(qp - ref).sum())
        if best is None or rec["_score"] < best["_score"]:
            best = rec
    # logged expected joints (pendant convention, kit IK) vs readback
    logs = []
    rdir = f"{SNAP}/runs/realarm"
    for run in sorted(os.listdir(rdir)):
        p = os.path.join(rdir, run, "log.jsonl")
        if not os.path.exists(p):
            continue
        recs = [json.loads(l) for l in open(p) if l.strip()]
        for r in recs:
            if r.get("kind") == "send" and r.get("expected_joints") and abs(r["R11"] - r["target"][0]) < 0.06:
                q = np.asarray(K.pendant_to_urdf(r["expected_joints"]), float)
                qr = {n: math.radians(v) for n, v in zip(names, q)}
                Tw = urdf_fk(joints, "fanuc_world", {})
                Tf = np.linalg.inv(Tw) @ urdf_fk(joints, "tool0", qr)
                tgt = np.array(r["target"][:3], float)   # kit cup-tip frame (sheet at -325)
                logs.append({"run": run[:15], "step": r["step"], "target_cup_kit": rnd(tgt, 2),
                             "flange_fk_from_expected_joints": rnd(Tf[:3, 3] * 1000, 2),
                             "flange_minus_cup_xyz": rnd(Tf[:3, 3] * 1000 - tgt, 2)})
    dz = [l["flange_minus_cup_xyz"][2] for l in logs]
    dxy = [math.hypot(*l["flange_minus_cup_xyz"][:2]) for l in logs]
    for rec in res["solutions"]:
        rec.pop("_score", None)
    res["logged_expected_joints"] = logs
    res["summary"] = {
        "method": "IK of PR[21] (flange) with robot_lab lab/kinematics.py, then FK through urdf/lrmate200ic5l_cell.urdf "
                  "parsed independently; also FK of the 'expected_joints' logged by realarm on 5 Dec",
        "pr21_joint_solutions": len(sols),
        "pr21_chosen_q_pendant_deg": best["q_pendant_deg"] if best else None,
        "pr21_flange_fk_err_mm": best["flange_err_mm"] if best else None,
        "pr21_cup_tip_fk_mm": best["cup_tip_fk_mm"] if best else None,
        "logged_moves_checked": len(logs),
        "logged_moves_note": "sends whose R[11] differs from the target (servo-shifted, joints are for the planned point) are skipped",
        "logged_flange_minus_cup_z_mm": [round(min(dz), 2), round(max(dz), 2)] if dz else None,
        "logged_flange_minus_cup_xy_mm_max": round(max(dxy), 2) if dxy else None,
        "note": "the logged expected_joints are the kit's IK with ITS cup length (245 mm in hackathon_cell.json tool), "
                "so flange - cup Z there shows the kit's tool length, not the real 250.283; real joint angles were not read",
        "real_joint_readback": "NOT AVAILABLE (no joint angles were read off the robot); PR[21] config N U T, 0, 0, 0",
    }
    return res


def write_usda(cell, T_world_sheet):
    try:
        from pxr import Gf, Sdf, Usd, UsdGeom
    except ImportError:
        print("usd-core not installed: skipped usd/cell.usda")
        return
    d = os.path.join(HERE, "usd")
    os.makedirs(d, exist_ok=True)
    path = os.path.join(d, "cell.usda")
    if os.path.exists(path):
        os.remove(path)
    stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    stage.GetRootLayer().customLayerData = {"generator": "build_cell.py", "frame": "FANUC WORLD, metres, Z up",
                                            "source": "cell_measured.json"}
    cellx = UsdGeom.Xform.Define(stage, "/World/Cell")
    cellx.GetPrim().SetDocumentation("FANUC WORLD frame. In the Antioch build each env is lifted +0.33 m so the plate top "
                                     "is at Z 0: put this Xform under the env and translate it by (0, 0, 0.33).")

    def xf(prim_path, T_mm):
        x = UsdGeom.Xform.Define(stage, prim_path)
        Tm = np.array(T_mm, float).copy()
        Tm[:3, 3] /= 1000.0
        x.AddTransformOp().Set(Gf.Matrix4d(Tm.T.tolist()))   # USD row-vector convention
        return x

    # robot mount: reference the robot USD here (robot_lab asset/arm.usd or Isaac's URDF import)
    rb = xf("/World/Cell/RobotMount", H(np.eye(3), [0, 0, -330.0]))
    rb.GetPrim().SetDocumentation("robot base_link (mounting face) at WORLD Z -330 mm: add a reference to the LR Mate USD "
                                  "(e.g. robot_lab/asset/arm.usd, default prim /arm) or import urdf/lrmate200ic5l_cell.urdf")
    # plate
    pl = UsdGeom.Cube.Define(stage, "/World/Cell/Plate")
    pl.GetSizeAttr().Set(1.0)
    pl.AddTranslateOp().Set(Gf.Vec3d(-0.175, 0.285, -0.335))
    pl.AddScaleOp().Set(Gf.Vec3f(0.55, 0.81, 0.01))
    pl.GetDisplayColorAttr().Set([Gf.Vec3f(0.6, 0.6, 0.62)])
    # sheet (frame + board)
    sh = xf("/World/Cell/Sheet", T_world_sheet)
    bd = UsdGeom.Cube.Define(stage, "/World/Cell/Sheet/Board")
    bd.GetSizeAttr().Set(1.0)
    bd.AddTranslateOp().Set(Gf.Vec3d(0.210, 0.1485, 0.0025))
    bd.AddScaleOp().Set(Gf.Vec3f(0.420, 0.297, 0.005))
    bd.GetDisplayColorAttr().Set([Gf.Vec3f(0.95, 0.95, 0.95)])
    sh.GetPrim().SetDocumentation("sheet frame: x along ids 0->5, y down the sheet, z INTO the board. Apply an ArUco "
                                  "texture (realcam/sheet.py render_sheet) to the board's -z face for marker tests.")
    # marker centres as small points (for checks)
    pts = UsdGeom.Points.Define(stage, "/World/Cell/SheetMarkerCentres")
    pts.GetPointsAttr().Set([Gf.Vec3f(*(np.array(m["centre_world_mm"]) / 1000.0)) for m in cell["sheet"]["markers"]])
    pts.GetWidthsAttr().Set([0.004] * 24)
    # PR[21] cup tip
    p = cell["pr21"]["cup_tip_world_mm"]["value"]
    xf("/World/Cell/PR21_cup_tip", H(wpr(-180, 0, 39.125), p))
    # cameras
    for role in ("A", "B"):
        cm = cell["cameras"][role]
        e, k = cm["extrinsics"], cm["intrinsics"]
        name = f"/World/Cell/Cam{role}"
        T = np.array(e["usd_camera"]["T_world_from_cam_usd_m"], float)
        cam = UsdGeom.Camera.Define(stage, name)
        cam.AddTransformOp().Set(Gf.Matrix4d(T.T.tolist()))
        u = k["usd"]
        cam.GetFocalLengthAttr().Set(u["focalLength_mm"])
        cam.GetHorizontalApertureAttr().Set(u["horizontalAperture_mm"])
        cam.GetVerticalApertureAttr().Set(u["verticalAperture_mm"])
        cam.GetHorizontalApertureOffsetAttr().Set(u["horizontalApertureOffset_mm"])
        cam.GetVerticalApertureOffsetAttr().Set(u["verticalApertureOffset_mm"])
        cam.GetClippingRangeAttr().Set(Gf.Vec2f(*u["clippingRange_m"]))
        cam.GetProjectionAttr().Set("perspective")
        cam.GetPrim().SetDocumentation(f"pole camera {role}, 1920x1080, fx {k['fx']} (ESTIMATE), pose MEASURED "
                                       f"{cell['_meta']['camera_pose_time']}; aperture units follow USD (tenths of a scene unit "
                                       f"in the schema, but Isaac reads them as mm: only focal/aperture ratio matters)")
        cam.GetPrim().CreateAttribute("cell:resolution", Sdf.ValueTypeNames.Int2).Set(Gf.Vec2i(k["width"], k["height"]))
    stage.GetRootLayer().Save()


if __name__ == "__main__":
    main()
