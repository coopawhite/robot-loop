"""Check every primitive move of a plan before anything moves (laptop side, no robot needed).

For each move, along the whole straight line (sampled every 10 mm):
  * reach and joint limits (closed-form IK, lab/kinematics.py), IK branch kept continuous from the start pose
  * the controller program's box and the TOUCH height limit (lab/precheck.py TargetCheck, profile from settings)
  * wrist singularity margin: |J5| (MOTN-023 risk), and J5 changing sign on a move
  * a configuration flip (a joint jumping more than config_flip_deg between samples: the real controller
    stops a linear move there)
  * table / plate: the cup tip may not go more than cup_below_plate_mm below the plate top; the flange and
    the wrist centre must stay clear of it; a contact point must be over the plate or the board
  * speed: speed_pct is capped (settings speed.max_speed_pct of the T1 250 mm/s)
Also runs the same targets through the simulator's own limits (profile "sim") so the report can say
"fine in the simulator, refused by TOUCH because ...".

  rep = validate(plan_dict, cfg)      -> {"ok", "problems", "warnings", "prims": [...], "touch": {...}, ...}
"""
from __future__ import annotations

import math
from typing import List, Optional

import numpy as np

from lab import kinematics as K
from lab.precheck import TargetCheck

from . import plan as P
from .config import touch_limits


def home_pose(cfg) -> List[float]:
    q = K.pendant_to_urdf(cfg["home_joints_pendant"])
    return K.matrix_to_pose(K.fk(q, K.Tool(z=cfg["tool"]["cup_offset_z"]))).tolist()


def _interp(a, b, n):
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b.copy()
    d[3:] = a[3:] + np.array([K.angle_wrap(x) for x in (b[3:] - a[3:])])
    for i in range(1, n + 1):
        s = i / n
        p = a + s * (d - a)
        yield p


def _move_check(cfg, a, b, q_seed, tool, st) -> dict:
    """Sample the straight line a -> b; IK with a continuous seed."""
    cl = st["clearance"]
    wr = st["wrist"]
    plate = float(cfg["plate"]["top_z"])
    dist = float(np.linalg.norm(np.asarray(b[:3]) - np.asarray(a[:3])))
    n = int(min(60, max(2, math.ceil(dist / 10.0))))
    probs, warns = [], []
    j5min, j5_signs, worst_flip = 1e9, set(), 0.0
    min_flange, min_wrist = 1e9, 1e9
    q = None if q_seed is None else np.asarray(q_seed, float)
    lim_close = 1e9
    for p in _interp(a, b, n):
        try:
            qn = K.ik_pose(p, q, tool)
        except K.Unreachable:
            probs.append(f"the line leaves the arm's reach near ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f}) (MOTN-018)")
            q = None
            break
        if q is not None:
            jump = float(np.max(np.abs(qn - q)))
            worst_flip = max(worst_flip, jump)
        q = qn
        j5 = float(q[4])
        j5min = min(j5min, abs(j5))
        if abs(j5) > 0.5:
            j5_signs.add(j5 > 0)
        fr = K.fk_frames(q)
        min_wrist = min(min_wrist, float(fr[4][2, 3]))
        min_flange = min(min_flange, float(fr[6][2, 3]))
        lim = K.URDF_LIMITS_DEG
        lim_close = min(lim_close, float(np.min(np.minimum(q - lim[:, 0], lim[:, 1] - q))))
    if q is not None:
        if j5min < float(wr["problem_deg"]):
            probs.append(f"wrist singularity: |J5| gets down to {j5min:.1f} deg (MOTN-023 risk; fix: raise the board "
                         f"200 mm, move the target nearer the base, or add a Wjnt move on the pendant)")
        elif j5min < float(wr["warn_deg"]):
            warns.append(f"near the wrist singularity: |J5| down to {j5min:.1f} deg")
        if len(j5_signs) > 1:
            probs.append("J5 changes sign on this move: the wrist flips through its singularity (MOTN-023)")
        if worst_flip > float(cl["config_flip_deg"]):
            probs.append(f"a joint jumps {worst_flip:.0f} deg between two points 10 mm apart: configuration flip "
                         f"(the controller stops a linear move here)")
        if min_flange < plate + float(cl["flange_above_plate_mm"]):
            probs.append(f"the flange comes within {min_flange - plate:.0f} mm of the plate (limit "
                         f"{cl['flange_above_plate_mm']:.0f} mm)")
        if min_wrist < plate + float(cl["wrist_above_plate_mm"]):
            probs.append(f"the wrist comes within {min_wrist - plate:.0f} mm of the plate (limit "
                         f"{cl['wrist_above_plate_mm']:.0f} mm)")
        if lim_close < float(cl["joint_limit_warn_deg"]):
            warns.append(f"a joint comes within {lim_close:.1f} deg of its limit")
    return {"q_end": None if q is None else q, "problems": probs, "warnings": warns,
            "j5_min_deg": None if j5min > 1e8 else round(j5min, 1), "dist_mm": round(dist, 1),
            "flange_min_above_plate_mm": None if min_flange > 1e8 else round(min_flange - plate, 1)}


def validate(plan: dict, cfg, profile: Optional[str] = None, start_pose=None, start_joints_pendant=None) -> dict:
    st = cfg["realarm"]
    profile = profile or cfg["hackathon"].get("profile", "touch")
    norm = P.normalise(plan, st)
    tl = touch_limits(cfg)
    chk = TargetCheck(cfg, profile)
    sim_chk = TargetCheck(cfg, "sim")
    z_cap = chk.z_cap()
    fixed = tl["pr21_wpr"] if profile == "touch" else None
    v2 = bool(tl.get("v2"))
    prims = P.expand(norm["steps"], cfg, z_cap=z_cap, fixed_wpr=fixed, yaw_on_fixed=v2)
    tool = K.Tool(z=float(cfg["tool"]["cup_offset_z"]))
    plate = float(cfg["plate"]["top_z"])
    cl = st["clearance"]
    cap_pct = float(st["speed"]["max_speed_pct"])
    t1 = float(st["speed"]["t1_limit_mm_s"])
    warns = list(norm["warnings"])
    probs = [f"plan: {p}" for p in norm["problems"]]
    for n, s in enumerate(norm["steps"]):
        if s["speed_pct"] > cap_pct:
            warns.append(f"step {n + 1}: speed_pct {s['speed_pct']:.0f} cut to {cap_pct:.0f} "
                         f"({cap_pct / 100 * t1:.0f} mm/s; T1 caps the real arm at {t1:.0f} mm/s)")
        if profile == "touch" and not v2 and s["op"] in ("move", "pick", "place") and abs(s["yaw_deg"]) > 1.0:
            warns.append(f"step {n + 1}: yaw {s['yaw_deg']:.0f} deg is ignored on the real arm (TOUCH keeps PR[21]'s "
                         f"orientation, R = {tl['pr21_wpr'][2]:.0f})")
    if P.is_learned(plan):
        warns.append(f"plan source '{plan.get('source')}' is a learned policy: on the real arm it runs in SHADOW mode "
                     f"(checked and logged, nothing moves) unless --allow-policy-motion")
    cur = list(start_pose) if start_pose is not None else home_pose(cfg)
    q = K.pendant_to_urdf(start_joints_pendant if start_joints_pendant is not None else cfg["home_joints_pendant"])
    rows = []
    t_est = 0.0
    cup, cup_ang = 0, 0.0                 # TOUCH2: R[14] written with every move (1 while a part is held)
    for pr in prims:
        row = {**pr.to_dict(), "ok": True, "problems": [], "warnings": []}
        if pr.kind == "move":
            r = chk.check(pr.pose, cur)
            row["problems"] += r["problems"]
            row["warnings"] += r["warnings"]
            row["reach_margin_mm"] = r["reach_margin_mm"]
            rs = sim_chk.check(pr.pose, cur)
            row["sim_profile_ok"] = rs["ok"]
            z = pr.pose[2]
            if profile == "touch" and z - tl["pr21_z"] < tl["r13_min"] - 0.5:
                row["problems"].append(f"R[13] = {z - tl['pr21_z']:.0f} mm is below TOUCH's minimum {tl['r13_min']:.0f} "
                                       f"(TOUCH would refuse it, R[10] = 9)")
            if z < plate - float(cl["cup_below_plate_mm"]):
                row["problems"].append(f"cup target {z - plate:.0f} mm below the plate top (into the table)")
            if pr.contact:
                pl = cfg["plate"]
                if not (pl["x_min"] <= pr.pose[0] <= pl["x_max"] and pl["y_min"] <= pr.pose[1] <= pl["y_max"]):
                    row["problems"].append(f"contact point ({pr.pose[0]:.0f}, {pr.pose[1]:.0f}) is not over the plate or board")
            m = _move_check(cfg, cur, pr.pose, q, tool, st)
            row["problems"] += [p for p in m["problems"] if p not in " ".join(row["problems"])]
            row["warnings"] += m["warnings"]
            row["j5_min_deg"] = m["j5_min_deg"]
            row["dist_mm"] = m["dist_mm"]
            row["flange_min_above_plate_mm"] = m["flange_min_above_plate_mm"]
            if m["q_end"] is not None:
                q = m["q_end"]
                row["joints_pendant"] = [round(float(v), 1) for v in K.urdf_to_pendant(q)]
            v = max(1.0, pr.speed_pct / 100.0 * t1)
            row["speed_mm_s"] = round(v, 1)
            t_est += m["dist_mm"] / v + 0.3
            row["touch"] = {"R11": round(pr.pose[0], 1), "R12": round(pr.pose[1], 1),
                            "R13": round(pr.pose[2] - tl["pr21_z"], 1)}
            if v2:
                ang = round(K.angle_wrap(pr.pose[5] - tl["pr21_wpr"][2]), 1)
                row["touch"]["R15"] = ang
                row["touch"]["R14"] = cup
                cup_ang = ang
                if abs(ang) > tl["angle_max"] + 1e-6:
                    row["problems"].append(f"wrist angle R[15] = {ang:.0f} deg is outside TOUCH2's +-{tl['angle_max']:.0f} "
                                           f"(TOUCH2 would refuse it, R[10] = 9)")
            cur = list(pr.pose)
        elif pr.kind == "check" and pr.pose is not None:
            d = float(np.linalg.norm(np.asarray(pr.pose[:3]) - np.asarray(cur[:3])))
            if d > 1.0:
                row["warnings"].append(f"checkpoint is {d:.0f} mm from where the plan leaves the arm")
        elif pr.kind == "vacuum":
            row["touch"] = {"R14": (1 if pr.vacuum else 2), "R15": cup_ang} if v2 else {}
            cup = 1 if pr.vacuum else 0
            row["mode"] = "R[14] (touch v2 draft)" if v2 else "manual: Alastair switches RO[1] on the pendant"
        elif pr.kind == "wait":
            t_est += pr.seconds
        row["ok"] = not row["problems"]
        rows.append(row)
    collide = _collide_check(rows, cfg, start_pose)
    for row in rows:
        for p in row["problems"]:
            probs.append(f"#{row['i'] + 1} {row['label']}: {p}")
    sim_ok = all(r.get("sim_profile_ok", True) for r in rows) and not norm["problems"]
    return {"ok": not probs, "profile": profile, "problems": probs, "warnings": warns, "prims": rows,
            "n_moves": sum(1 for r in rows if r["kind"] == "move"), "est_time_s": round(t_est, 1),
            "z_cap": z_cap, "z_cap_above_plate_mm": round(z_cap - plate, 1), "box": chk.box, "describe": chk.describe(),
            "touch": tl, "tool_z": float(cfg["tool"]["cup_offset_z"]), "cell_tool_z": cfg.get("cell_tool_z"),
            "plate_z": plate, "learned": P.is_learned(plan), "sim_profile_ok": sim_ok, "touch_v2": v2,
            "layout": cfg["hackathon"].get("layout"), "collide": collide}


def _collide_check(rows, cfg, start_pose) -> Optional[dict]:
    """collide/guard.py static_check on every plan (5 Dec 13:17 near miss: the wrist camera nearly hit the
    trolley handrail): camera poles, robot base, handrail, the arm itself, the held brick, wrist turns low down.
    Its refusals become this plan's problems.  start_pose None (dry run): the first move's path is not checked
    (the real run checks it from the live position).  Off only with collide.static_check false in settings.json."""
    if not ((cfg["realarm"].get("collide") or {}).get("static_check", True)):
        return None
    from collide.guard import static_check
    res = static_check(rows, cfg, start_pose=start_pose)
    for row in rows:
        g = res["per_row"].get(row["i"])
        if not g:
            continue
        row["collide_min_clearance_mm"] = g["min_clearance_mm"]
        row["problems"] += [f"collision model: {p}" for p in g["problems"]]
        row["warnings"] += [f"collision model: {w}" for w in g["warnings"] if w.startswith(("close:", "the wrist turns"))]
        row["ok"] = not row["problems"]
    return {"ok": res["ok"], "ms": res["ms"], "bar_yaw": res["bar_yaw"], "rails": res["rails"]}
