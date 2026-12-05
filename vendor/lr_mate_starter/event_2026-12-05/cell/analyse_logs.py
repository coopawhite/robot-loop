"""Noise model of the real cell from the 5 Dec logs -> noise_model.json.

Sources (Dell snapshot): realcam/poses.json, realcam/sheet2robot.json, runs/realcam/find_*/find.json,
runs/realcam/servo_corrections.jsonl, runs/realarm/*/log.jsonl, runs/realcam/locate_*/{A,B}_raw.jpg,
plus validation/validation_report.json (run validate_cameras.py first for the static tool-marker check).
Run:  python3 analyse_logs.py   (then build_cell.py again to copy derived tool markers into cell_measured.json)
"""
from __future__ import annotations

import glob
import json
import math
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SNAP = "/home/claude/handover/dell_snapshot_20261205"
L_CUP = 250.283
PR21_R = 39.125


def load(p):
    return json.load(open(p))


S2R = load(f"{SNAP}/realcam/sheet2robot.json")
PHI = math.radians(S2R["phi_deg"])
ROT = np.array([[math.cos(PHI), -math.sin(PHI)], [math.sin(PHI), math.cos(PHI)]])
T2 = np.array(S2R["t"], float)
Z_SHEET = -325.0


def to_sheet(X, Y):
    q = ROT.T @ (np.array([X, Y], float) - T2)
    return np.array([q[0], -q[1]])


def sheet_to_world(p):
    c, s = math.cos(PHI), math.sin(PHI)
    M = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1.0]])
    return M @ np.asarray(p, float) + np.array([T2[0], T2[1], Z_SHEET])


def Rflange(r_deg=PR21_R):
    r = math.radians(r_deg)
    Rz = np.array([[math.cos(r), -math.sin(r), 0], [math.sin(r), math.cos(r), 0], [0, 0, 1]])
    return Rz @ np.diag([1.0, -1.0, -1.0])        # W -180, P 0


def stats(a):
    a = np.asarray(a, float)
    return {"n": int(a.size), "mean": round(float(a.mean()), 3), "std": round(float(a.std(ddof=1)) if a.size > 1 else 0.0, 3),
            "min": round(float(a.min()), 3), "max": round(float(a.max()), 3)}


def logs():
    out = {}
    for p in sorted(glob.glob(f"{SNAP}/runs/realarm/*/log.jsonl")):
        out[os.path.basename(os.path.dirname(p))] = [json.loads(l) for l in open(p) if l.strip()]
    return out


def main():
    nm = {"_meta": {"generated_by": "analyse_logs.py", "units": "mm, px, s, deg",
                    "sources": "Dell snapshot 5 Dec 2026 (runs/realcam, runs/realarm, realcam/*.json)",
                    "how_to_use": "each block has 'measured' (what the logs show) and 'randomise' (recommended sim range)"}}
    poses = load(f"{SNAP}/realcam/poses.json")

    # ---------------- 1. camera locate (extrinsic fit) and repeatability
    loc = {r: {"rms_px": poses[r]["rms_px"], "rms_mm_est": poses[r]["rms_mm_est"],
               "worst_marker_px": max(poses[r]["per_marker_rms_px"].values())} for r in ("A", "B")}
    # re-solve the 10:45 images (fewer markers: arm in view) with the same K and compare camera centres
    import sys
    sys.path.insert(0, "/home/claude/robot_lab")
    from realcam import sheet as SH          # read only
    rep = {}
    for r in ("A", "B"):
        K = np.array(poses[r]["K"], float)
        out = {}
        for tag_ in ("104521", "104804"):
            img = cv2.imread(f"{SNAP}/runs/realcam/locate_20261205_{tag_}/{r}_raw.jpg")
            mk = SH.detect_markers(img)
            try:
                p = SH.locate_camera(mk, K, np.zeros(5), min_markers=6)
                out[tag_] = p
            except ValueError as e:
                out[tag_] = {"error": str(e)}
        if all("C_sheet_mm" in out[k] for k in out):
            C1, C2 = np.array(out["104521"]["C_sheet_mm"]), np.array(out["104804"]["C_sheet_mm"])
            R1, R2 = np.array(out["104521"]["R"]), np.array(out["104804"]["R"])
            ang = math.degrees(math.acos(max(-1, min(1, (np.trace(R1 @ R2.T) - 1) / 2))))
            rep[r] = {"n_markers_1045": out["104521"]["n_markers"], "n_markers_1048": out["104804"]["n_markers"],
                      "rms_px_1045": out["104521"]["rms_px"], "centre_shift_mm": round(float(np.linalg.norm(C1 - C2)), 2),
                      "centre_shift_xyz_mm": np.round(C1 - C2, 2).tolist(), "rotation_change_deg": round(ang, 3)}
    nm["camera_locate"] = {
        "measured": {"reprojection": loc, "repeatability_1045_vs_1048": rep,
                     "note": "same cameras 3 min apart; the 10:45 solve used only the markers the arm did not hide. "
                             "Centre shift is mostly along the viewing axis (depth is the weak direction with ESTIMATED fx)."},
        "randomise": {"extrinsic_position_mm_sigma": 5.0, "extrinsic_rotation_deg_sigma": 0.3,
                      "fx_fy_px": [1330, 1470], "cx_cy_offset_px": 20, "k1": [-0.1, 0.1],
                      "corner_noise_px_sigma": 0.7, "note": "corner noise reproduces ~1.0-1.1 px locate RMS"},
    }

    # ---------------- 2. sheet2robot
    nm["sheet2robot"] = {"measured": {k: S2R[k] for k in ("rms_mm", "max_mm", "residuals_mm", "n_points",
                                                         "scale_robot_over_sheet", "tilt_mm_per_100mm", "z_spread_mm")},
                         "randomise": {"xy_offset_mm_sigma": 1.3, "yaw_deg_sigma": 0.2, "scale": [0.994, 1.002],
                                       "surface_z_mm": [-1.5, 1.5], "tilt_mm_per_100mm": [0.0, 0.3]}}

    # ---------------- 3. cube find (two pole cameras)
    finds = []
    for p in sorted(glob.glob(f"{SNAP}/runs/realcam/find_*/find.json")):
        d = load(p)
        for c in d["cubes"]:
            pc = c.get("per_cam", [])
            rec = {"run": os.path.basename(os.path.dirname(p)), "kind": c["kind"], "size_mm": c["size_mm"],
                   "n_cams": c.get("n_cams"), "disagree_mm": c.get("disagree_mm"), "confidence": c.get("confidence")}
            if len(pc) == 2:
                a, b = pc
                rec["A_minus_B_sheet_xy_mm"] = [round((a["sheet_x"] - b["sheet_x"]) * (1 if a["cam"] == "A" else -1), 2),
                                                round((a["sheet_y"] - b["sheet_y"]) * (1 if a["cam"] == "A" else -1), 2)]
                rec["yaw_disagree_deg"] = round(abs(a["sheet_yaw"] - b["sheet_yaw"]), 1)
            finds.append(rec)
    two = [f for f in finds if f.get("n_cams") == 2]
    nm["cube_find"] = {
        "measured": {"detections": finds,
                     "per_camera_disagreement_mm": stats([f["disagree_mm"] for f in two]),
                     "summary": "Clean scenes (arm away, right cube size): A/B disagree 0.6-4.9 mm (02:08, 02:16, 10:52, orange 10:53). "
                                "Outliers: 10:53 green 35.6 mm - the cup was hovering right over the green cube (visible in "
                                "find_20261205_105346 images: occlusion of the top face); 01:54 green 26.9 mm - find assumed a "
                                "75 mm cube for a 60 mm one, and the blue compressor tank was found as 'blue' cubes. A reads "
                                "lower sheet x than B in 6 of 7 pairs (mean -1 mm on clean scenes). Fused = mean of A and B, "
                                "so a disagreement d gives up to d/2 error."},
        "randomise": {"per_camera_xy_mm_sigma": 1.5, "per_camera_bias_mm": [0, 3], "outlier_prob_when_arm_over_cube": 0.5,
                      "outlier_xy_mm": [15, 40], "yaw_deg_sigma": 3.0, "miss_prob_single_camera": 0.1,
                      "false_positive_prob": 0.05,
                      "note": "model each camera separately: fused = mean; reject when disagreement > 15 mm like the real code should"},
    }

    # ---------------- 4. servo (tool markers 48/49): latency and bias
    L = logs()
    recs = [json.loads(l) for l in open(f"{SNAP}/runs/realcam/servo_corrections.jsonl")]
    by_sess = {}
    for r in recs:
        by_sess.setdefault(r["session"], []).append(r)
    rows = []
    for run, ev in L.items():
        looks = [e for e in ev if e["kind"] == "servo_look"]
        sess = [s for s in by_sess if any(e["kind"] == "servo_on" and e["wall"].replace("-", "").replace(" ", "_").replace(":", "")[:15] == s for e in ev)]
        if not looks or not sess:
            continue
        srecs = by_sess[sess[0]]
        rb = [e for e in ev if e["kind"] == "readback"]
        for e, r in zip(looks, srecs):
            before = [x for x in rb if x["t"] <= e["t"]]
            cur = np.array(before[-1]["readback"][:2]) if before else None
            prev = np.array(before[-2]["readback"][:2]) if len(before) > 1 else None
            dt = round(e["t"] - before[-1]["t"], 3) if before else None
            meas = np.array(r["cup_sheet_xy"], float)
            row = {"run": run[:15], "step": r["step"], "it": r["it"], "part": r["part"], "how": r["how"],
                   "dt_after_readback_s": dt, "err_mm_logged": r["err_mm"], "cup_sheet_meas": r["cup_sheet_xy"],
                   "robot_now_sheet": np.round(to_sheet(*cur), 2).tolist(),
                   "meas_minus_now_mm": np.round(meas - to_sheet(*cur), 2).tolist()}
            if prev is not None:
                row["robot_prev_sheet"] = np.round(to_sheet(*prev), 2).tolist()
                row["meas_minus_prev_mm"] = np.round(meas - to_sheet(*prev), 2).tolist()
            m = r["markers"]
            if "48" in m and "49" in m:
                row["sep_48_49_mm"] = round(float(np.linalg.norm(np.array(m["48"]["centre"][:2]) - np.array(m["49"]["centre"][:2]))), 2)
                row["z_48_minus_49_mm"] = round(m["48"]["centre"][2] - m["49"]["centre"][2], 2)
            rows.append((row, r, cur, prev))
    # which hypothesis explains the data?  fresh frame (now) for looks > 1 s after the readback, stale (prev) otherwise
    fresh, stale_now, stale_prev = [], [], []
    for row, r, cur, prev in rows:
        if row["dt_after_readback_s"] is not None and row["dt_after_readback_s"] > 1.0:
            fresh.append(row["meas_minus_now_mm"])
        elif "meas_minus_prev_mm" in row:
            stale_now.append(row["meas_minus_now_mm"])
            stale_prev.append(row["meas_minus_prev_mm"])
    def spread(v):
        v = np.array(v, float)
        return {"n": len(v), "mean_xy": np.round(v.mean(0), 2).tolist(), "std_xy": np.round(v.std(0, ddof=1), 2).tolist() if len(v) > 1 else None}
    # bias per part (stale-corrected pairing) in the FLANGE frame
    pair_sheet = {}
    flange_markers = {"48": [], "49": []}
    for row, r, cur, prev in rows:
        use = cur if (row["dt_after_readback_s"] or 0) > 1.0 else prev
        if use is None:
            continue
        d_sheet = np.array(r["cup_sheet_xy"]) - to_sheet(*use)
        pair_sheet.setdefault(r["part"], []).append(d_sheet)
        # robot pose for that frame: cup tip xy = use, z = commanded height (sheet + cup_height)
        pf = np.array([use[0], use[1], Z_SHEET + r["cup_height_mm"] + L_CUP])
        Rf = Rflange()
        for mid in ("48", "49"):
            if mid in r["markers"]:
                pw = sheet_to_world(r["markers"][mid]["centre"])
                flange_markers[mid].append(Rf.T @ (pw - pf))
    bias = {}
    for part, v in pair_sheet.items():
        v = np.array(v)
        # sheet offset -> robot offset (camera-thinks-cup minus robot cup)
        rob = np.array([ROT @ np.array([d[0], -d[1]]) for d in v])
        fl = np.array([(Rflange()[:2, :2].T @ d) for d in rob])
        bias[part] = {"n": len(v), "sheet_xy_mean": np.round(v.mean(0), 2).tolist(),
                      "sheet_xy_std": np.round(v.std(0, ddof=1), 2).tolist() if len(v) > 1 else None,
                      "robot_xy_mean": np.round(rob.mean(0), 2).tolist(),
                      "flange_xy_mean": np.round(fl.mean(0), 2).tolist(),
                      "magnitude_mm": round(float(np.linalg.norm(v.mean(0))), 2)}
    fm = {k: np.array(v) for k, v in flange_markers.items() if v}
    val_path = os.path.join(HERE, "validation", "validation_report.json")
    static = load(val_path).get("tool_markers_static_find_105346") if os.path.exists(val_path) else None
    seps = [row["sep_48_49_mm"] for row, *_ in rows if "sep_48_49_mm" in row]
    dz = [row["z_48_minus_49_mm"] for row, *_ in rows if "z_48_minus_49_mm" in row]
    nm["servo"] = {
        "measured": {
            "looks": [row for row, *_ in rows],
            "frame_latency": {
                "finding": "A look taken 0.06-0.08 s after a FINE readback sees the arm where it was BEFORE that move "
                           "(meas - previous pose is constant; meas - current pose jumps by the move). Looks taken >1 s "
                           "after the move see the current pose. So the pole-camera frames are about one move stale "
                           "(MJPG driver buffer of a few frames; flush/grab several frames or wait ~0.3-0.5 s).",
                "fresh_looks_meas_minus_now": spread(fresh) if fresh else None,
                "quick_looks_meas_minus_now": spread(stale_now) if stale_now else None,
                "quick_looks_meas_minus_prev": spread(stale_prev) if stale_prev else None,
                "consequence": "run 1 (green): the 2nd look repeated the 1st (12.1 -> 12.2 mm) because the frame was "
                               "stale, cumulative correction 19.6/14.3 -> 24.3 mm > 20 mm cap -> stopped. Run 2 (orange): "
                               "it 0 7.8 mm, it 1 7.6 mm (stale), it 2 1.0 mm (shows it 1's pose), so the arm overshot "
                               "by ~7.6 mm before descending; the place servo then oscillated (8.5, 7.6, 17.0, 8.8 mm)."},
            "marker_to_cup_bias": {
                "per_part_stale_corrected": bias,
                "static_fresh_frames_find_105346": static,
                "finding": "With latency removed the camera's 'cup' (midpoint of 48/49) sits a steady 7.7 mm (orange, "
                           "sheet x ~89) to 12.1 mm (green, sheet x ~251) from the commanded cup. The fresh, static "
                           "images (arm still, 10:53) give the midpoint 11.9 mm along flange -X: so most of the bias is "
                           "the bar/marker geometry relative to the cup axis (or a cup x/y TCP offset), and ~4 mm "
                           "varies with position (single-marker PnP with estimated intrinsics)."},
            "single_marker_pnp": {"separation_48_49_mm": stats(seps) if seps else None,
                                  "z_48_minus_49_mm": stats(dz) if dz else None,
                                  "note": "each marker seen by ONE camera (49 by A, 48 by B), so no triangulation; "
                                          "the bar is level, so the 3-11 mm z difference is PnP depth error"},
            "cap_mm": 20.0, "iterations_max": 3,
        },
        "randomise": {"frame_latency_moves": [0, 1], "frame_latency_s": [0.03, 0.25],
                      "tool_marker_axis_offset_flange_mm": {"x": [-14, -6], "y": [-3, 3]},
                      "marker_xy_noise_mm_sigma": 0.5, "marker_depth_noise_mm_sigma": 4.0,
                      "position_dependent_bias_mm": [0, 5], "marker_dropout_prob": 0.1},
    }
    if fm:
        tm = {"tag": "INFERRED", "source": "servo_corrections.jsonl markers paired with the readback pose the frame really "
                                           "showed (latency-corrected); single-marker PnP, +-5 mm. Cross-check: static images "
                                           "find_105346 in validation/validation_report.json",
              "markers": {}}
        for k, v in fm.items():
            tm["markers"][k] = {"position_flange_mm": {"value": np.round(v.mean(0), 1).tolist(), "tag": "INFERRED",
                                                       "std_mm": np.round(v.std(0, ddof=1), 1).tolist() if len(v) > 1 else None,
                                                       "n": len(v)},
                                "size_mm": 22.5, "normal": "faces away from the flange (down), roughly"}
        mid = (fm["48"].mean(0) + fm["49"].mean(0)) / 2 if "48" in fm and "49" in fm else None
        if mid is not None:
            tm["midpoint_flange_xy_mm"] = np.round(mid[:2], 1).tolist()
            tm["note"] = ("cup axis assumed on the flange Z axis; the midpoint of 48/49 is NOT on it (see servo bias). "
                          "Put the measured axis offset into realcam/tool.json axis_offset or fix the bar.")
        nm["derived_tool_markers"] = tm

    # ---------------- 5. robot motion: readback error and move times
    rb_err, moves = [], []
    for run, ev in L.items():
        last_pos = None
        pending = None
        for e in ev:
            if e["kind"] == "live_precheck":
                last_pos = np.array(e["pose"][:3], float)
            if e["kind"] in ("send", "servo_send"):
                pending = e
            if e["kind"] == "readback":
                rb_err.append(e["err_mm"])
                if pending is not None and last_pos is not None:
                    d = float(np.linalg.norm(np.array(e["readback"][:3]) - last_pos))
                    if d > 0.5:
                        moves.append((d, e["t"] - pending["t"], run[:15]))
                last_pos = np.array(e["readback"][:3], float)
                pending = None
    mv = np.array([(d, t) for d, t, _ in moves])
    A = np.c_[np.ones(len(mv)), mv[:, 0]]
    coef, *_ = np.linalg.lstsq(A, mv[:, 1], rcond=None)
    resid = mv[:, 1] - A @ coef
    nm["robot"] = {
        "measured": {"readback_err_mm": stats(rb_err), "n_moves_timed": len(mv),
                     "move_distance_mm": stats(mv[:, 0]), "send_to_readback_s": stats(mv[:, 1])},
        "move_time_model": {"value": {"t_s = a + d_mm / v": True, "a_s": round(float(coef[0]), 3),
                                      "v_mm_s": round(float(1 / coef[1]), 1) if coef[1] > 0 else None,
                                      "resid_std_s": round(float(resid.std()), 3)},
                            "tag": "MEASURED", "source": "realarm logs 5 Dec: 'send' -> 'readback' time vs distance "
                                                         "(includes laptop<->controller round trip, FINE settling, and the "
                                                         "pendant override of that run, 10-25 % of 100 mm/s)"},
        "randomise": {"position_mm_sigma": 0.02, "speed_scale": [0.7, 1.3], "settle_s": [0.1, 0.5],
                      "command_latency_s": [0.2, 1.0]},
    }

    # ---------------- 6. suction
    nm["suction"] = {"measured": {"picks_5dec": "02:09 and 02:17 runs: 4 picks + 4 places of 60 mm cubes, no drop logged; "
                                                "10:53 run: 1 pick + place (orange) completed after servo",
                                  "dwell": "laptop waits 0.1 s after R[14]; TOUCH2 waits 0.30 s after each RO change"},
                     "randomise": {"vacuum_kpa": [35, 70], "seal_time_s": [0.1, 0.4], "lateral_misalignment_ok_mm": 10,
                                   "drop_prob_per_transfer": 0.02}}

    # ---------------- 7. recommended domain randomisation (summary)
    nm["recommended_domain_randomisation"] = {
        "priority": ["camera frame latency (0-1 move stale)", "tool-marker -> cup axis offset 6-14 mm",
                     "per-camera cube find bias/outliers (up to 36 mm on some colours)",
                     "intrinsics fx 1330-1470 px and k1 +-0.1", "sheet2robot +-1.3 mm, yaw +-0.2 deg"],
        "camera_extrinsics": nm["camera_locate"]["randomise"],
        "cube_find": nm["cube_find"]["randomise"],
        "servo": nm["servo"]["randomise"],
        "robot": nm["robot"]["randomise"],
        "suction": nm["suction"]["randomise"],
        "lighting": {"mean_brightness": [100, 130], "colour_temperature_K": [3000, 6500],
                     "note": "index_0..2 mean brightness 106-126; A and B have different white balance (warm vs cool) in "
                             "the real images, wb/exposure are on auto (cams.json null)"},
    }
    with open(os.path.join(HERE, "noise_model.json"), "w") as f:
        json.dump(nm, f, indent=1)
    print(json.dumps({"latency": nm["servo"]["measured"]["frame_latency"],
                      "bias": nm["servo"]["measured"]["marker_to_cup_bias"]["per_part_stale_corrected"],
                      "tool": nm.get("derived_tool_markers"), "locate_rep": rep,
                      "robot": nm["robot"]}, indent=1))


if __name__ == "__main__":
    main()
