"""collide/model.py: the arm, the suction tool and a held brick as capsules, the fixed things in the cell, and a fast
check of one straight TOUCH2 move against a World (obstacle prisms + a height map).

Pure geometry: nothing here talks to a robot, a register or a camera.  It returns verdicts only.  Webcams and this
model are NOT a safety device: the deadman, T1 speed and the e-stop stay the real protection.

Frames (see collide/types.py): robot X, Y in mm; h = mm above the sheet (= R[13] for the cup tip); capsules are in
WORLD mm (Z is WORLD Z = SHEET_Z_WORLD + h).

How check_move works:
  * The straight cup-tip line is sampled every `step_mm` (the wrist angle is interpolated too).  Each sample gets IK
    in the taught arm configuration (front, elbow up, J5 negative, as at PR[21]).  A sample that cannot be reached,
    needs another configuration, comes within 8 deg of J5 = 0 or 5 deg of a joint limit, or makes a joint jump
    between samples is a problem.
  * Every capsule at every sample is grown by half of how far its end points move to the next / previous sample,
    so what happens BETWEEN samples is covered (conservative by up to step/2 for the tool).
  * Capsule vs vertical prism (box / cylinder): the minimum of the prism's signed distance along the capsule's axis
    (convex, found by a vectorised golden-section search), minus the radius.
  * Height map: occupied cells are merged into row runs (heights rounded UP to `hm_quant_mm`) and checked as boxes.
    Cells nobody could see are boxes `unseen_safe_h` tall, checked against the wrist, tool and held brick (policy).
  * Table: the sheet (h 0) / trolley plate (h -5) / floor beyond, by each capsule's lowest point.
  * Self-collision: wrist, tool and held brick vs the base column, the J2 housing and the upper arm; the forearm vs
    the base column.
  * Contact: obstacles named in `ignore` (the target) need no clearance, but only the cup / held brick may touch them.
    contact="pick": the CUP may go up to `press_allow_mm` into an ignored thing; contact="place": the HELD BRICK may
    go up to `place_allow_mm` into an ignored thing or the table (the bellows takes up the press).  Both only on a
    straight up/down move, within `contact_zone_mm` of its low end.

All sizes are estimates from photos and data sheets: they live in ARM_RADII, TOOL_GEOM and CELL below.
"""
from __future__ import annotations

import copy
import json
import math
import os
from typing import Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

from lab import kinematics as K

from .types import (PR21_R_DEG, SHEET_Z_WORLD, TOOL_LEN, Capsule, Hit, MoveCheck, Obstacle, World)

HERE = os.path.dirname(os.path.abspath(__file__))
KIT = os.path.dirname(HERE)

# --------------------------------------------------------------------------------------------------------------
# Geometry config (ALL ESTIMATES; err slightly large).  Correct the numbers here, not in the code.
# --------------------------------------------------------------------------------------------------------------
# Arm link capsule radii (mm).  Rough sizes given on 5 Dec: base column ~100 up to WORLD Z -60, J2 housing ~110,
# upper arm ~60, forearm ~50, wrist ~45.  Each is rounded UP 5 mm because none is measured.
ARM_RADII = {
    "base": 105.0,          # J1 base column, WORLD Z -330 (mounting face) .. -60
    "base_top_z": -60.0,
    "shoulder": 115.0,      # J2 housing, a capsule along the J2 axis
    "shoulder_half_width": 60.0,
    "upper_arm": 65.0,      # J2 -> J3
    "elbow": 70.0,          # J3 housing, J3 axis -> forearm start (A3 = 75)
    "forearm": 55.0,        # forearm start -> J5 centre (D4 = 410)
    "wrist": 50.0,          # J5 centre -> flange (D6 = 80)
}

# The suction tool (from photos, good to about 10 mm).  d = mm from the flange face down the tool axis;
# u = mm along the bar, v = mm across it.  The bar's direction is NOT MEASURED: bar_yaw_world_deg is the direction
# of the bar's +u end (the ejector / camera end) in robot XY (deg from +X) when R[15] = 0; it turns with R[15].
TOOL_GEOM = {
    "tool_len": TOOL_LEN,                                   # flange face to cup lip (measured 5 Dec)
    "bar_yaw_world_deg": 0.0,                               # NOT MEASURED: check against a photo from above
    "standoff": {"d0": 0.0, "d1": 60.0, "r": 30.0},         # flange to bar
    "bar": {"d": 66.0, "length": 150.0, "width": 26.0, "thick": 12.0},   # aluminium bar 60-72 mm from the flange
    "ejector": {"u": 60.0, "d0": 72.0, "d1": 125.0, "r": 20.0},          # Schmalz ejector under the +u end
    "camera": {"u": 60.0, "d": 160.0, "width": 94.0, "r": 22.0},         # C920 under the ejector, across the bar
    "legs": {"u": 29.0, "d0": 72.0, "d1": 142.0, "sx": 23.0, "sy": 22.0},  # two printed legs at +-29 mm along u
    "base": {"d0": 142.0, "d1": 156.0, "dia": 71.0},       # round printed base (one capsule, errs tall)
    "plunger": {"d0": 156.0, "d1": 210.0, "r": 10.0},      # spring plunger (its ball end reaches the cup at 220)
    "cup": {"dia": 42.0, "height": 30.0},                  # bellows cup; its lip is the tip (tool_len)
    # held object: a brick hangs under the cup with its top face at the lip; its LONG side points along
    # held_yaw_world_deg (+ R[15]) in robot XY.  0 matches robot-loop's convention (block angle = wrist angle).
    "held_default": {"size": [128.0, 64.0, 38.4]},         # yellow_2x4 (khaki_tall_2x4 is 128 x 64 x 76.8)
    "held_yaw_world_deg": 0.0,
    "held_cell_mm": 22.0,     # the held box is split into horizontal capsules of about this cross-section
}

BRICKS = {"yellow_2x4": [128.0, 64.0, 38.4], "khaki_tall_2x4": [128.0, 64.0, 76.8]}

# The cell around the arm.
CELL = {
    "touch_box": {"x": [-510.0, 160.0], "y": [150.0, 745.0], "h": [0.0, 500.0]},   # TOUCH2's box (read back 12:06)
    "sheet_rect": {"x": [-400.0, 20.0], "y": [290.0, 590.0], "h": 0.0},             # the A3 sheet, approx.
    "plate_rect": {"x": [-450.0, 100.0], "y": [-120.0, 690.0], "h": -5.0, "thick": 20.0},  # trolley plate, approx.
    "floor_h": -700.0,              # beyond the plate edge (a guess; nothing up there to hit)
    "press_allow_mm": 20.0,         # pick: the cup may go this far into the ignored brick (bellows ~15 mm)
    "place_allow_mm": 10.0,         # place: the held brick may go this far into the ignored thing / table (press)
    "contact_zone_mm": 40.0,        # contact allowed only within this distance of the low end of the move
    "contact_max_sideways_mm": 5.0,  # ... and only if the move is straight down/up
    "self_clearance_mm": 10.0,
    "warn_extra_mm": 10.0,          # warn when clearance is under clearance_mm + this
    "j5_min_deg": 8.0,              # refuse within 8 deg of J5 = 0 (wrist singularity)
    "limit_margin_deg": 5.0,        # refuse within 5 deg of a joint limit
    "max_joint_step_deg": 25.0,     # a joint swinging more than this between two samples = the wrist flips
    "seed_pendant": [111.8, 29.6, -65.6, 0.0, -24.4, -72.7],    # PR[21] (cup pose [-189.485, 473.568, 0, 0])
    "pole": {"dia": 50.0, "offset": [0.0, 0.0], "h0": -5.0},    # pole under each pole camera (NOT MEASURED)
    "camera_body": {"dia": 120.0, "below": 50.0, "above": 50.0},  # C920 + clamp around the camera centre
    "base_obstacle": {"dia": 210.0, "h0": -5.0, "h1": 265.0},     # the robot's base column as an Obstacle
    "handle": {"enabled": False, "x": -480.0, "y": -150.0, "size": [60.0, 600.0], "h0": -5.0, "h1": 400.0,
               "yaw_deg": 0.0, "note": "cart handle: NOT MEASURED, off by default"},
    "compressor": {"enabled": False, "x": 0.0, "y": -300.0, "size": [300.0, 300.0], "h0": -500.0, "h1": 100.0,
                   "yaw_deg": 0.0, "note": "compressor: NOT MEASURED, off by default"},
    "unseen_policy": "refuse",      # "refuse" | "warn" | "ignore": tool / held brick below unseen_safe_h over unseen
    "unseen_safe_h": 150.0,
    "hm_min_h": 3.0,                # height-map cells lower than this are bare table
    "hm_quant_mm": 5.0,             # height-map heights rounded UP to this before merging cells
    "ignore_grow_mm": 10.0,         # height-map cells this close to an ignored obstacle belong to it
    "ignore_h_tol_mm": 20.0,
    "margin_report_mm": 100.0,      # pairs further apart than clearance + this are not measured
}

TABLE_KINDS = ("plate", "sheet", "floor", "table")   # handled by the table rule, not as prisms
SELF_KINDS = ("base",)                               # handled by self-collision (the base column capsule)

ARM_PARTS = ("base column", "shoulder", "upper arm", "elbow", "forearm", "wrist")
TOOL_PARTS = ("standoff", "bar", "ejector", "camera", "leg +", "leg -", "tool base", "plunger", "cup")
SELF_PAIRS = [(a, b) for a in ("wrist",) + TOOL_PARTS + ("held",) for b in ("base column", "shoulder", "upper arm")] \
    + [("forearm", "base column")]
WORDS = {"base column": "robot base", "shoulder": "robot shoulder", "standoff": "tool stem", "bar": "tool bar",
         "ejector": "vacuum ejector", "camera": "wrist camera", "leg +": "tool leg", "leg -": "tool leg",
         "cup": "suction cup", "held cube": "held cube", "held brick": "held brick"}

_GOLD = (math.sqrt(5.0) - 1.0) / 2.0
_TOOL = K.Tool(z=TOOL_LEN)
INF = 999.0


def _word(part: str) -> str:
    return WORDS.get(part, part)


def _is_held(name: str) -> bool:
    return name.startswith("held")


def load_cfg(path: Optional[str] = None) -> dict:
    """CELL defaults, overlaid with collide/config.json's "model" block if that file exists."""
    cfg = copy.deepcopy(CELL)
    path = path or os.path.join(HERE, "config.json")
    try:
        with open(path) as f:
            extra = json.load(f).get("model", {})
        for k, v in extra.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)
            else:
                cfg[k] = v
    except (OSError, ValueError, AttributeError):
        pass
    return cfg


# --------------------------------------------------------------------------------------------------------------
# Inverse kinematics in the taught configuration
# --------------------------------------------------------------------------------------------------------------
_PHI_DEG = math.degrees(math.atan2(K.A3, K.D4))


def _tcp_pose(cup_pose) -> list:
    x, y, h = float(cup_pose[0]), float(cup_pose[1]), float(cup_pose[2])
    a = float(cup_pose[3]) if len(cup_pose) > 3 else 0.0
    return [x, y, SHEET_Z_WORLD + h, -180.0, 0.0, PR21_R_DEG + a]


def _flags(q_urdf, wc_angle: float) -> Tuple[bool, bool, bool]:
    """(front, elbow sign, J5 negative) of a URDF solution; wc_angle = atan2 of the wrist centre (deg)."""
    front = math.cos(math.radians(q_urdf[0] - wc_angle)) > 0.0
    j3p = K.angle_wrap(q_urdf[2] - q_urdf[1])
    elbow = K.angle_wrap(j3p + _PHI_DEG + q_urdf[1] - 90.0) < 0.0
    return bool(front), bool(elbow), bool(q_urdf[4] < 0.0)


def _wc_angle(T: np.ndarray) -> float:
    """Wrist-centre azimuth (deg) of a TCP transform."""
    Tf = T @ _TOOL_INV
    wc = Tf[:3, 3] - K.D6 * (Tf[:3, :3] @ K._TOOL0_FROM_LINK6.T)[:, 0]
    return math.degrees(math.atan2(wc[1], wc[0]))


_TOOL_INV = np.linalg.inv(_TOOL.matrix())
_SEED_URDF = K.pendant_to_urdf(CELL["seed_pendant"])
_REF_FLAGS = _flags(_SEED_URDF, _wc_angle(K.pose_to_matrix(_tcp_pose([-189.485, 473.568, 0.0, 0.0]))))
_W = np.array([1.0, 1.0, 1.0, 0.6, 0.6, 0.3])


def _ik(cup_pose, seed_urdf=None) -> Tuple[Optional[np.ndarray], str]:
    """URDF joints in the taught configuration closest to the seed, or (None, reason)."""
    T = K.pose_to_matrix(_tcp_pose(cup_pose))
    sols = K.ik_all(T, _TOOL)
    if not sols:
        return None, "out of the arm's reach (or past a joint limit)"
    wa = _wc_angle(T)
    good = [q for q in sols if _flags(q, wa) == _REF_FLAGS]
    if not good:
        return None, "only reachable with a different arm configuration"
    seed = _SEED_URDF if seed_urdf is None else np.asarray(seed_urdf, float)
    q = min(good, key=lambda q: float(np.sum(_W * np.abs(q - seed))))
    if np.linalg.norm(K.fk(q, _TOOL)[:3, 3] - T[:3, 3]) > 0.5:          # guards against a branch error
        return None, "not solvable (IK check failed)"
    return q, ""


# ---- batched IK / FK along a line (same maths as lab.kinematics, vectorised over samples; tested against it)
def _rz(a):
    c, s = np.cos(a), np.sin(a)
    z, o = np.zeros_like(a), np.ones_like(a)
    return np.stack([np.stack([c, -s, z], -1), np.stack([s, c, z], -1), np.stack([z, z, o], -1)], -2)


def _ry(a):
    c, s = np.cos(a), np.sin(a)
    z, o = np.zeros_like(a), np.ones_like(a)
    return np.stack([np.stack([c, z, s], -1), np.stack([z, o, z], -1), np.stack([-s, z, c], -1)], -2)


def _rx(a):
    c, s = np.cos(a), np.sin(a)
    z, o = np.zeros_like(a), np.ones_like(a)
    return np.stack([np.stack([o, z, z], -1), np.stack([z, c, -s], -1), np.stack([z, s, c], -1)], -2)


def _fk_batch(q_urdf):
    """Origins (S, 7, 3) and rotations (S, 7, 3, 3) of J1..J6 and tool0, as K.fk_frames, for (S, 6) URDF degrees."""
    q = np.radians(np.asarray(q_urdf, float))
    S = q.shape[0]
    rots = [_rz(q[:, 0]), _ry(q[:, 1]), _ry(-q[:, 2]), _rx(-q[:, 3]), _ry(-q[:, 4]), _rx(-q[:, 5])]
    offs = [np.zeros(3), np.array([K.A1, 0, 0]), np.array([0, 0, K.A2]), np.array([0, 0, K.A3]),
            np.array([K.D4, 0, 0]), np.array([K.D6, 0, 0])]
    Rc = np.broadcast_to(np.eye(3), (S, 3, 3))
    p = np.zeros((S, 3))
    Os, Rs = [], []
    for off, Rj in zip(offs, rots):
        p = p + Rc @ off
        Rc = Rc @ Rj
        Os.append(p), Rs.append(Rc)
    Os.append(p)
    Rs.append(Rc @ K._TOOL0_FROM_LINK6)
    return np.stack(Os, 1), np.stack(Rs, 1)


def _ik_line(poses, seed_urdf=None):
    """URDF joints (S, 6) in the taught configuration for cup poses (S, 4), continuous along the line, and a reason
    per sample ("" = fine).  Only the front / elbow / J5 branch of PR[21] is solved."""
    P = np.asarray(poses, float).reshape(-1, 4)
    S = len(P)
    r = np.radians(PR21_R_DEG + P[:, 3])
    Rt = _rz(r) @ _rx(np.full(S, math.radians(-180.0)))            # TCP orientation, W -180, P 0
    tcp = np.c_[P[:, 0], P[:, 1], SHEET_Z_WORLD + P[:, 2]]
    flange = tcp - TOOL_LEN * Rt[:, :, 2]
    R06 = Rt @ K._TOOL0_FROM_LINK6.T
    wc = flange - K.D6 * R06[:, :, 0]
    q1 = np.arctan2(wc[:, 1], wc[:, 0])
    rr = np.hypot(wc[:, 0], wc[:, 1]) - K.A1
    z = wc[:, 2]
    D = np.hypot(rr, z)
    L3 = math.hypot(K.D4, K.A3)
    cg = (D * D - K.A2 ** 2 - L3 ** 2) / (2 * K.A2 * L3)
    reach = np.abs(cg) <= 1.0
    best = None
    for sgn in (1.0, -1.0):
        delta = sgn * np.arccos(np.clip(cg, -1, 1))
        a = np.arctan2(z, rr) - np.arctan2(L3 * np.sin(delta), K.A2 + L3 * np.cos(delta))
        q2 = math.pi / 2 - a
        q3 = (a + delta - math.radians(_PHI_DEG)) + q2
        R03 = _rz(q1) @ _ry(q2) @ _ry(-q3)
        Mx = np.swapaxes(R03, 1, 2) @ R06
        cb = np.clip(Mx[:, 0, 0], -1, 1)
        for wsg in (1.0, -1.0):
            bb = wsg * np.arccos(cb)
            sb = np.sin(bb)
            sbs = np.where(np.abs(sb) < 1e-7, 1.0, sb)
            cc = np.where(np.abs(sb) < 1e-7, np.arctan2(Mx[:, 2, 1], Mx[:, 1, 1]),
                          np.arctan2(Mx[:, 0, 1] / sbs, Mx[:, 0, 2] / sbs))
            aa = np.where(np.abs(sb) < 1e-7, 0.0, np.arctan2(Mx[:, 1, 0] / sbs, -Mx[:, 2, 0] / sbs))
            q = K.angle_wrap(np.degrees(np.stack([q1, q2, q3, -aa, -bb, -cc], 1)))
            j3p = K.angle_wrap(q[:, 2] - q[:, 1])
            elbow = K.angle_wrap(j3p + _PHI_DEG + q[:, 1] - 90.0) < 0.0
            match = (elbow == _REF_FLAGS[1]) & ((q[:, 4] < 0.0) == _REF_FLAGS[2])
            if best is None:
                best, got = q.copy(), match.copy()
            else:
                best = np.where((match & ~got)[:, None], q, best)
                got |= match
    q = best
    # J3, J4, J6 can also be reached at +/- 360: start nearest the seed, then stay continuous along the line
    seed = _SEED_URDF if seed_urdf is None else np.asarray(seed_urdf, float)
    for k in (2, 3, 5):
        col = q[:, k]
        col[0] = col[0] + 360.0 * np.round((seed[k] - col[0]) / 360.0)
        if S > 1:
            d = np.diff(col)
            col[1:] = col[0] + np.cumsum(d - 360.0 * np.round(d / 360.0))
        q[:, k] = col
    why = np.full(S, "", dtype=object)
    lim = K.URDF_LIMITS_DEG
    inlim = np.all((q >= lim[:, 0]) & (q <= lim[:, 1]), axis=1)
    # a sample that left the limits that way may still be reachable at another +/-360 variant (as K.ik_all finds):
    # take the variant nearest the seed; the jump this makes is then reported as a flip
    for i in np.nonzero(~inlim & reach & got)[0]:
        for k in (2, 3, 5):
            c0 = q[i, k] - 360.0 * np.round((q[i, k] - seed[k]) / 360.0)
            c = c0 + 360.0 * np.arange(-2, 3)
            c = c[(c >= lim[k, 0]) & (c <= lim[k, 1])]
            if len(c):
                q[i, k] = c[np.argmin(np.abs(c - seed[k]))]
    inlim = np.all((q >= lim[:, 0]) & (q <= lim[:, 1]), axis=1)
    why[~inlim] = "past a joint limit"
    why[~got] = "only reachable with a different arm configuration"
    why[~reach] = "out of the arm's reach"
    ok = why == ""
    if np.any(ok):                                                # guard against a branch error
        O, Rs = _fk_batch(q[ok])
        tip = O[:, 6] + TOOL_LEN * Rs[:, 6, :, 2]
        bad = np.linalg.norm(tip - tcp[ok], axis=1) > 0.5
        idx = np.nonzero(ok)[0][bad]
        why[idx] = "not solvable (IK check failed)"
    return q, why


def joints_for(cup_pose, seed=None) -> Optional[np.ndarray]:
    """Pendant joints (deg) for a cup pose [x, y, h, angle] in the taught configuration; None = unreachable.
    `seed`: pendant joints to stay close to (default: PR[21]'s)."""
    q, _ = _ik(cup_pose, None if seed is None else K.pendant_to_urdf(seed))
    return None if q is None else K.urdf_to_pendant(q)


def _joint_problems(q_urdf, cfg) -> List[Tuple[str, str]]:
    """[(key, text)] for J5 near 0 and joints near their limits."""
    out = []
    j5 = float(q_urdf[4])
    if abs(j5) < cfg["j5_min_deg"]:
        out.append(("j5", f"the wrist would be nearly straight (J5 = {j5:.0f} deg; it must stay at least "
                          f"{cfg['j5_min_deg']:.0f} deg from 0)"))
    lim, m = K.URDF_LIMITS_DEG, cfg["limit_margin_deg"]
    p = K.urdf_to_pendant(q_urdf)
    for k in range(6):
        if q_urdf[k] < lim[k, 0] + m or q_urdf[k] > lim[k, 1] - m:
            out.append((f"lim{k}", f"J{k + 1} would be within {m:.0f} deg of its limit (J{k + 1} = {p[k]:.0f} deg)"))
    return out


# --------------------------------------------------------------------------------------------------------------
# Capsules
# --------------------------------------------------------------------------------------------------------------
HeldT = Union[None, float, int, dict, Sequence[float]]


def held_size(held: HeldT, geom: Optional[dict] = None) -> Optional[Tuple[float, float, float]]:
    """(long, short, height) mm of what the cup holds.  held: None / 0 = nothing; a number = a cube of that size;
    {"size": [l, w, h]} (optionally "yaw_deg": extra turn vs the wrist); "default" = TOOL_GEOM's held_default."""
    if held is None or held is False:
        return None
    if isinstance(held, str):
        if held == "default":
            held = (geom or TOOL_GEOM)["held_default"]
        elif held in BRICKS:
            return tuple(float(v) for v in BRICKS[held])
        else:
            raise ValueError(f"unknown held object {held!r}")
    if isinstance(held, dict):
        s = [float(v) for v in held["size"]]
        if len(s) != 3:
            raise ValueError("held size must be [l, w, h]")
        return (max(s[0], s[1]), min(s[0], s[1]), s[2]) if s[0] >= s[1] else (s[1], s[0], s[2])
    if isinstance(held, (list, tuple, np.ndarray)):
        return held_size({"size": list(held)})
    a = float(held)
    return None if a <= 0 else (a, a, a)


def _held_extra_yaw(held) -> float:
    if isinstance(held, dict):
        s = held["size"]
        extra = float(held.get("yaw_deg", 0.0))
        return extra + (90.0 if float(s[1]) > float(s[0]) else 0.0)
    return 0.0


def _tool_local(geom: dict, held: HeldT):
    """Tool (and held object) capsules in the tool0 frame (Z down the tool axis).
    Returns a (N,3), b (N,3), r (N,), names, under (N,): how far the capsule reaches below the real bottom."""
    g = geom
    L = g["tool_len"]

    def axes(yaw_world_deg):
        # tool0 is rotated by R = PR21_R_DEG + angle about the vertical and flipped (W = -180); a direction at
        # yaw t in tool0's XY plane points along world yaw R - t.  Choosing t = PR21_R_DEG - yaw_world_deg puts it
        # at world yaw yaw_world_deg + angle.
        t = math.radians(PR21_R_DEG - yaw_world_deg)
        u = np.array([math.cos(t), math.sin(t), 0.0])
        v = np.array([-math.sin(t), math.cos(t), 0.0])
        return u, v

    u, v = axes(g["bar_yaw_world_deg"])
    z = np.array([0.0, 0.0, 1.0])

    def P(du, dv, d):
        return du * u + dv * v + d * z

    A, B, R, N, U = [], [], [], [], []

    def add(a, b, r, n, under=0.0):
        A.append(a), B.append(b), R.append(float(r)), N.append(n), U.append(float(under))

    s = g["standoff"]
    add(P(0, 0, s["d0"]), P(0, 0, s["d1"]), s["r"], "standoff")
    b = g["bar"]
    rb = math.hypot(b["width"] / 2.0, b["thick"] / 2.0)             # covers the bar's cross-section
    add(P(-b["length"] / 2.0, 0, b["d"]), P(b["length"] / 2.0, 0, b["d"]), rb, "bar")
    e = g["ejector"]
    add(P(e["u"], 0, e["d0"]), P(e["u"], 0, e["d1"]), e["r"], "ejector")
    c = g["camera"]
    hw = max(0.0, c["width"] / 2.0 - c["r"])
    add(P(c["u"], -hw, c["d"]), P(c["u"], hw, c["d"]), c["r"], "camera")
    lg = g["legs"]
    rl = math.hypot(lg["sx"], lg["sy"]) / 2.0
    add(P(lg["u"], 0, lg["d0"]), P(lg["u"], 0, lg["d1"]), rl, "leg +")
    add(P(-lg["u"], 0, lg["d0"]), P(-lg["u"], 0, lg["d1"]), rl, "leg -")
    bs = g["base"]                                   # 71 x 14 mm disc as a ball: right sideways, ~28 mm too tall
    dm = (bs["d0"] + bs["d1"]) / 2.0
    add(P(0, 0, dm), P(0, 0, dm), bs["dia"] / 2.0, "tool base")
    pl = g["plunger"]
    add(P(0, 0, pl["d0"]), P(0, 0, pl["d1"]), pl["r"], "plunger")
    cp = g["cup"]
    rc = cp["dia"] / 2.0
    # cup: a capsule of the lip radius ending at the lip, so it covers the lip ring but reaches rc below the lip
    add(P(0, 0, L - cp["height"]), P(0, 0, L), rc, "cup", under=rc)
    sz = held_size(held, g)
    if sz:
        l, w, hh = sz
        name = "held cube" if not isinstance(held, (dict, str, list, tuple, np.ndarray)) else "held brick"
        hu, hv = axes(g["held_yaw_world_deg"] + _held_extra_yaw(held))
        cell = float(g.get("held_cell_mm", 22.0))
        nw, nh = max(1, math.ceil(w / cell - 1e-9)), max(1, math.ceil(hh / cell - 1e-9))
        cw, ch = w / nw, hh / nh
        rho = math.hypot(cw, ch) / 2.0              # covers one cross-section cell; ends overshoot by rho
        for i in range(nw):
            for k in range(nh):
                dv = -w / 2.0 + (i + 0.5) * cw
                d = L + (k + 0.5) * ch
                under = rho - ch / 2.0 if k == nh - 1 else 0.0
                add(dv * hv - l / 2.0 * hu + d * z, dv * hv + l / 2.0 * hu + d * z, rho, name, under)
    return np.array(A), np.array(B), np.array(R), N, np.array(U)


_TOOL_CACHE: Dict[str, tuple] = {}


def _tool_local_cached(geom: dict, held):
    key = json.dumps([geom, held if not isinstance(held, np.ndarray) else held.tolist()], sort_keys=True,
                     default=float)
    if key not in _TOOL_CACHE:
        if len(_TOOL_CACHE) > 64:
            _TOOL_CACHE.clear()
        _TOOL_CACHE[key] = _tool_local(geom, held)
    return _TOOL_CACHE[key]


def _arm_arrays_batch(q_urdf, held=None, geom=None):
    """(a (S,N,3), b (S,N,3), r (N,), names, under (N,)) for (S, 6) URDF joints, WORLD mm."""
    geom = TOOL_GEOM if geom is None else geom
    O, Rs = _fk_batch(np.atleast_2d(q_urdf))
    ra = ARM_RADII
    S = O.shape[0]
    yax = Rs[:, 1, :, 1]
    base_a = np.broadcast_to(np.array([0.0, 0.0, -330.0 + ra["base"]]), (S, 3))
    base_b = np.broadcast_to(np.array([0.0, 0.0, ra["base_top_z"]]), (S, 3))
    hw = ra["shoulder_half_width"]
    A = np.stack([base_a, O[:, 1] - hw * yax, O[:, 1], O[:, 2], O[:, 3], O[:, 4]], 1)
    B = np.stack([base_b, O[:, 1] + hw * yax, O[:, 2], O[:, 3], O[:, 4], O[:, 5]], 1)
    R = np.array([ra["base"], ra["shoulder"], ra["upper_arm"], ra["elbow"], ra["forearm"], ra["wrist"]])
    ta, tb, tr, tn, tu = _tool_local_cached(geom, held)
    Rm, t = Rs[:, 6], O[:, 6]
    TA = np.einsum("sij,nj->sni", Rm, ta) + t[:, None, :]
    TB = np.einsum("sij,nj->sni", Rm, tb) + t[:, None, :]
    return (np.concatenate([A, TA], 1), np.concatenate([B, TB], 1), np.concatenate([R, tr]),
            list(ARM_PARTS) + list(tn), np.concatenate([np.zeros(6), tu]))


def _arm_arrays(q_urdf, held=None, geom=None):
    """(a (N,3), b (N,3), r (N,), names, under (N,)) for the arm + tool + held object, WORLD mm."""
    geom = TOOL_GEOM if geom is None else geom
    F = K.fk_frames(q_urdf)
    o = [T[:3, 3] for T in F]
    ra = ARM_RADII
    A = [np.array([0.0, 0.0, -330.0 + ra["base"]]), o[1] - ra["shoulder_half_width"] * F[1][:3, 1],
         o[1], o[2], o[3], o[4]]
    B = [np.array([0.0, 0.0, ra["base_top_z"]]), o[1] + ra["shoulder_half_width"] * F[1][:3, 1],
         o[2], o[3], o[4], o[5]]
    R = [ra["base"], ra["shoulder"], ra["upper_arm"], ra["elbow"], ra["forearm"], ra["wrist"]]
    ta, tb, tr, tn, tu = _tool_local_cached(geom, held)
    T6 = F[6]
    Rm, t = T6[:3, :3], T6[:3, 3]
    a = np.vstack([np.array(A), ta @ Rm.T + t])
    b = np.vstack([np.array(B), tb @ Rm.T + t])
    r = np.concatenate([np.array(R), tr])
    return a, b, r, list(ARM_PARTS) + list(tn), np.concatenate([np.zeros(6), tu])


def robot_capsules(joints_pendant, held: HeldT = None, geom: Optional[dict] = None) -> List[Capsule]:
    """Arm links (base column, shoulder = J2 housing, upper arm, elbow, forearm, wrist) + tool pieces + the held
    object (`held`: None, a cube size in mm, or {"size": [l, w, h]}; several capsules named "held ..."), WORLD mm."""
    a, b, r, n, _ = _arm_arrays(K.pendant_to_urdf(joints_pendant), held, geom)
    return [Capsule(a[i].copy(), b[i].copy(), float(r[i]), n[i]) for i in range(len(r))]


def capsules_at(cup_pose, held: HeldT = None, seed=None) -> Optional[List[Capsule]]:
    """Capsules for a cup pose [x, y, h, angle] in the taught configuration; None = unreachable."""
    j = joints_for(cup_pose, seed)
    return None if j is None else robot_capsules(j, held)


# --------------------------------------------------------------------------------------------------------------
# Static obstacles
# --------------------------------------------------------------------------------------------------------------
class _S2R:
    """Minimal Sheet2Robot (same formula as realcam.calib.Sheet2Robot) for when realcam cannot be imported."""

    def __init__(self, d):
        self.phi = math.radians(float(d["phi_deg"]))
        self.t = np.array(d["t"], float)

    def to_robot(self, sx, sy):
        c, s = math.cos(self.phi), math.sin(self.phi)
        p = np.array([[c, -s], [s, c]]) @ np.array([sx, -sy]) + self.t
        return float(p[0]), float(p[1])


def _load_s2r():
    with open(os.path.join(KIT, "realcam", "sheet2robot.json")) as f:
        d = json.load(f)
    try:
        from realcam.calib import Sheet2Robot
        return Sheet2Robot(d)
    except Exception:           # realcam may need cv2; the formula is simple enough to repeat
        return _S2R(d)


def static_obstacles(cam_poses_sheet: Optional[dict] = None, s2r=None, cfg: Optional[dict] = None) -> List[Obstacle]:
    """Camera poles + camera bodies (from poses.json C_sheet_mm through Sheet2Robot), the trolley plate, the robot's
    base column, and the cart handle / compressor boxes when enabled in the config (off by default: not measured).
    Kinds "plate" and "base" are for drawing and masking; check_move covers them with its table rule and its
    self-collision check instead of as prisms."""
    cfg = load_cfg() if cfg is None else cfg
    if cam_poses_sheet is None:
        try:
            with open(os.path.join(KIT, "realcam", "poses.json")) as f:
                cam_poses_sheet = json.load(f)
        except (OSError, ValueError):
            cam_poses_sheet = {}
    if s2r is None and cam_poses_sheet:
        s2r = _load_s2r()
    out: List[Obstacle] = []
    pole, body = cfg["pole"], cfg["camera_body"]
    for name, p in sorted(cam_poses_sheet.items()):
        C = p.get("C_sheet_mm") if isinstance(p, dict) else None
        if C is None:
            continue
        x, y = s2r.to_robot(float(C[0]), float(C[1]))
        hc = -float(C[2])                       # sheet z is INTO the table
        px, py = x + pole["offset"][0], y + pole["offset"][1]
        out.append(Obstacle("pole", px, py, (pole["dia"], pole["dia"]), float(pole["h0"]), hc, shape="cyl",
                            label=f"pole {name}", source="static", confidence=0.7))
        out.append(Obstacle("camera", x, y, (body["dia"], body["dia"]), hc - body["below"], hc + body["above"],
                            shape="cyl", label=f"camera {name}", source="static", confidence=0.7))
    pr = cfg["plate_rect"]
    out.append(Obstacle("plate", (pr["x"][0] + pr["x"][1]) / 2.0, (pr["y"][0] + pr["y"][1]) / 2.0,
                        (pr["x"][1] - pr["x"][0], pr["y"][1] - pr["y"][0]), pr["h"] - pr["thick"], pr["h"],
                        label="trolley plate", source="static", confidence=0.6))
    bo = cfg["base_obstacle"]
    out.append(Obstacle("base", 0.0, 0.0, (bo["dia"], bo["dia"]), bo["h0"], bo["h1"], shape="cyl",
                        label="robot base", source="static"))
    for key in ("handle", "compressor"):
        b = cfg.get(key) or {}
        if b.get("enabled"):
            out.append(Obstacle(key, float(b["x"]), float(b["y"]), tuple(b["size"]), float(b["h0"]), float(b["h1"]),
                                yaw_deg=float(b.get("yaw_deg", 0.0)), label=key, source="static", confidence=0.5))
    return out


# --------------------------------------------------------------------------------------------------------------
# Prisms and distances
# --------------------------------------------------------------------------------------------------------------
class _Prisms:
    """Vertical prisms as rows: centre (cx, cy, cz WORLD), cos/sin yaw, half sizes (hx, hy, hz), cyl flag."""

    def __init__(self):
        self.rows: List[tuple] = []
        self.labels: List[str] = []
        self.cat: List[str] = []        # "obstacle" | "ignored" | "unseen"

    def add(self, cx, cy, h0, h1, sx, sy, yaw_deg, cyl, label, cat):
        y = math.radians(yaw_deg)
        self.rows.append((cx, cy, SHEET_Z_WORLD + (h0 + h1) / 2.0, math.cos(y), math.sin(y),
                          sx / 2.0, (sx if cyl else sy) / 2.0, max(0.0, (h1 - h0) / 2.0), 1.0 if cyl else 0.0))
        self.labels.append(label)
        self.cat.append(cat)

    def arrays(self):
        return np.array(self.rows, float).reshape(-1, 9)


def _prism_sdf(P, Q):
    """Signed distance from points P (...,3) to prisms Q (...,9) (same leading shape).  Convex in P."""
    d0 = P[..., 0] - Q[..., 0]
    d1 = P[..., 1] - Q[..., 1]
    lx = Q[..., 3] * d0 + Q[..., 4] * d1
    ly = -Q[..., 4] * d0 + Q[..., 3] * d1
    qz = np.abs(P[..., 2] - Q[..., 2]) - Q[..., 7]
    cyl = Q[..., 8] > 0.5
    ax = np.where(cyl, np.hypot(lx, ly) - Q[..., 5], np.abs(lx) - Q[..., 5])
    ay = np.where(cyl, -1e9, np.abs(ly) - Q[..., 6])
    out = np.sqrt(np.maximum(ax, 0) ** 2 + np.maximum(ay, 0) ** 2 + np.maximum(qz, 0) ** 2)
    inside = np.minimum(np.maximum(np.maximum(ax, ay), qz), 0.0)
    return out + inside


def _seg_prism(a, b, Q, iters=30):
    """Minimum over the segment a-b of the prism SDF (golden-section search; the SDF of a convex prism is convex
    along a line).  Returns (min sdf, t at the minimum)."""
    ab = b - a

    def f(t):
        return _prism_sdf(a + t[:, None] * ab, Q)

    n = len(a)
    lo, hi = np.zeros(n), np.ones(n)
    c, d = hi - _GOLD, lo + _GOLD
    fc, fd = f(c), f(d)
    for _ in range(iters):
        m = fc < fd                                     # the minimum is in [lo, d]
        hi = np.where(m, d, hi)
        lo = np.where(m, lo, c)
        nc = np.where(m, hi - _GOLD * (hi - lo), d)
        nd = np.where(m, c, lo + _GOLD * (hi - lo))
        fnew = f(np.where(m, nc, nd))
        fc, fd = np.where(m, fnew, fd), np.where(m, fc, fnew)
        c, d = nc, nd
    t = np.where(fc < fd, c, d)
    fm = np.minimum(fc, fd)
    for te in (0.0, 1.0):                               # the ends (a flat SDF can leave the search short of them)
        fe = f(np.full(n, te))
        t = np.where(fe < fm, te, t)
        fm = np.minimum(fm, fe)
    return fm, t


def _seg_seg(p1, q1, p2, q2):
    """Distance between segments (vectorised, Ericson 5.1.9) and the closest point on the first."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a = np.sum(d1 * d1, -1)
    e = np.sum(d2 * d2, -1)
    f = np.sum(d2 * r, -1)
    c = np.sum(d1 * r, -1)
    b = np.sum(d1 * d2, -1)
    eps = 1e-9
    a_ok, e_ok = a > eps, e > eps
    a_s, e_s = np.where(a_ok, a, 1.0), np.where(e_ok, e, 1.0)
    denom = a * e - b * b
    s = np.where(denom > eps, np.clip((b * f - c * e) / np.where(denom > eps, denom, 1.0), 0, 1), 0.0)
    s = np.where(a_ok, s, 0.0)
    t = np.where(e_ok, (b * s + f) / e_s, 0.0)
    s = np.where(t < 0, np.where(a_ok, np.clip(-c / a_s, 0, 1), 0.0), s)
    s = np.where(t > 1, np.where(a_ok, np.clip((b - c) / a_s, 0, 1), 0.0), s)
    t = np.clip(t, 0, 1)
    c1 = p1 + s[..., None] * d1
    c2 = p2 + t[..., None] * d2
    return np.linalg.norm(c1 - c2, axis=-1), c1


# --------------------------------------------------------------------------------------------------------------
# The world as prisms
# --------------------------------------------------------------------------------------------------------------
def _inside_footprint(o: Obstacle, x, y, grow):
    dx, dy = x - o.x, y - o.y
    if o.shape == "cyl":
        return np.hypot(dx, dy) <= o.size[0] / 2.0 + grow
    c, s = math.cos(math.radians(o.yaw_deg)), math.sin(math.radians(o.yaw_deg))
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    return (np.abs(lx) <= o.size[0] / 2.0 + grow) & (np.abs(ly) <= o.size[1] / 2.0 + grow)


def _runs(mask, hq):
    """Row runs of equal height in `mask` (vectorised): arrays iy, ix0, ix1, h."""
    ny, nx = mask.shape
    v = np.where(mask, hq, np.nan)
    pad = np.full((ny, 1), np.nan)
    vv = np.hstack([pad, v, pad])
    a, b = vv[:, 1:], vv[:, :-1]
    change = ~((a == b) | (np.isnan(a) & np.isnan(b)))          # (ny, nx + 1): boundary before column k
    iy, k = np.nonzero(change)
    out_iy, out_i0, out_i1, out_h = [], [], [], []
    for row in np.unique(iy):
        ks = k[iy == row]
        for s0, s1 in zip(ks[:-1], ks[1:]):
            if mask[row, s0]:
                out_iy.append(row), out_i0.append(s0), out_i1.append(s1 - 1), out_h.append(hq[row, s0])
    return out_iy, out_i0, out_i1, out_h


def _world_prisms(world: World, ignore, cfg) -> _Prisms:
    pr = _Prisms()
    ign = set(ignore or ())
    ignored_obs = []
    for o in world.obstacles:
        if o.kind in TABLE_KINDS or o.kind in SELF_KINDS:
            continue
        name = o.label or o.kind
        cat = "ignored" if (o.label in ign or (not o.label and o.kind in ign)) else "obstacle"
        if cat == "ignored":
            ignored_obs.append(o)
        pr.add(o.x, o.y, o.h0, o.h1, o.size[0], o.size[1], o.yaw_deg, o.shape == "cyl", name, cat)
    hm = world.heightmap
    if hm is not None and np.asarray(hm.h).size:
        H = np.asarray(hm.h, float)
        seen = np.ones(H.shape, bool) if hm.seen is None else np.asarray(hm.seen, bool)
        ny, nx = H.shape
        X = hm.x0 + np.arange(nx)[None, :] * hm.cell + np.zeros((ny, 1))
        Y = hm.y0 + np.arange(ny)[:, None] * hm.cell + np.zeros((1, nx))
        absorbed = np.zeros(H.shape, bool)
        for o in ignored_obs:
            absorbed |= _inside_footprint(o, X, Y, cfg["ignore_grow_mm"] + hm.cell / 2.0) & \
                        (H <= o.h1 + cfg["ignore_h_tol_mm"])
        occ = seen & (H >= cfg["hm_min_h"]) & ~absorbed
        qn = max(0.1, float(cfg["hm_quant_mm"]))
        hq = np.ceil(H / qn) * qn
        for iy, i0, i1, h in zip(*_runs(occ, hq)):
            cx = hm.x0 + (i0 + i1) / 2.0 * hm.cell
            pr.add(cx, hm.y0 + iy * hm.cell, -50.0, float(h), (i1 - i0 + 1) * hm.cell, hm.cell, 0.0, False,
                   "something on the table (height map)", "obstacle")
        if cfg["unseen_policy"] != "ignore":
            uns = (~seen) & ~absorbed
            hu = np.full(H.shape, float(cfg["unseen_safe_h"]))
            for iy, i0, i1, h in zip(*_runs(uns, hu)):
                cx = hm.x0 + (i0 + i1) / 2.0 * hm.cell
                pr.add(cx, hm.y0 + iy * hm.cell, -50.0, float(h), (i1 - i0 + 1) * hm.cell, hm.cell, 0.0, False,
                       "an area no camera could see", "unseen")
    return pr


def _table_surface(lo_xy, hi_xy, cfg):
    """Highest table surface (h) under each XY box (lo, hi: (...,2))."""
    def hit(rect):
        return (hi_xy[..., 0] >= rect["x"][0]) & (lo_xy[..., 0] <= rect["x"][1]) & \
               (hi_xy[..., 1] >= rect["y"][0]) & (lo_xy[..., 1] <= rect["y"][1])
    s = np.full(lo_xy.shape[:-1], float(cfg["floor_h"]))
    s = np.where(hit(cfg["plate_rect"]), float(cfg["plate_rect"]["h"]), s)
    s = np.where(hit(cfg["sheet_rect"]), float(cfg["sheet_rect"]["h"]), s)
    return s


# --------------------------------------------------------------------------------------------------------------
# The check
# --------------------------------------------------------------------------------------------------------------
def _as_pose(p):
    p = [float(v) for v in p]
    return p + [0.0] * (4 - len(p)) if len(p) < 4 else p[:4]


def _in_box(p, cfg) -> List[str]:
    b = cfg["touch_box"]
    out = []
    for k, v, lo_hi in (("X", p[0], b["x"]), ("Y", p[1], b["y"]), ("height", p[2], b["h"])):
        if v < lo_hi[0] - 0.5 or v > lo_hi[1] + 0.5:
            out.append(f"{k} {v:.0f} mm is outside TOUCH2's box ({lo_hi[0]:.0f}..{lo_hi[1]:.0f}): it would refuse")
    return out


def _first_per_key(key, val):
    """Indices of the smallest val for each distinct key."""
    if len(key) == 0:
        return np.zeros(0, int)
    order = np.lexsort((val, key))
    ks = key[order]
    first = np.ones(len(ks), bool)
    first[1:] = ks[1:] != ks[:-1]
    return order[first]


def _evaluate(p_from, p_to, world, held, clearance_mm, ignore, step_mm, contact, cfg, geom, keep_profile=False):
    """The engine behind check_move / check_pose / clearance_profile."""
    cfg = load_cfg() if cfg is None else cfg
    geom = TOOL_GEOM if geom is None else geom
    if contact not in (None, "pick", "place"):
        raise ValueError("contact must be None, 'pick' or 'place'")
    a0, a1 = np.array(_as_pose(p_from)), np.array(_as_pose(p_to))
    problems, warnings = [], []
    for p, nm in ((a0, "start"), (a1, "end")):
        for t in _in_box(p, cfg):
            problems.append(f"move {nm}: {t}")
    dxyz = a1[:3] - a0[:3]
    L = float(np.linalg.norm(dxyz))
    rot_mm = abs(a1[3] - a0[3]) * math.pi / 180.0 * 120.0      # ~ the far end of the tool bar / camera
    n = int(math.ceil(max(L, rot_mm) / max(step_mm, 0.5) - 1e-9))
    n = max(n, 1) if (L > 1e-9 or rot_mm > 1e-9) else 0
    S = np.linspace(0.0, 1.0, n + 1)
    poses = a0[None, :] + S[:, None] * (a1 - a0)[None, :]

    # ---- IK along the line, one configuration (batched)
    Qall, why = _ik_line(poses)
    good = why == ""
    joint_probs: Dict[str, str] = {}
    ok_idx = np.nonzero(good)[0]
    qs = Qall[ok_idx]
    for j, i in enumerate(ok_idx):
        p = poses[i]
        at = f" near X{p[0]:.0f} Y{p[1]:.0f}, {p[2]:.0f} mm above the sheet"
        if j > 0 and i == ok_idx[j - 1] + 1:
            dq = np.abs(qs[j] - qs[j - 1])
            if dq.max() > cfg["max_joint_step_deg"]:
                k = int(np.argmax(dq))
                joint_probs.setdefault("flip", f"J{k + 1} would swing {dq[k]:.0f} deg in one short step{at} "
                                               f"(the wrist would flip)")
        for key, t in _joint_problems(qs[j], cfg):
            joint_probs.setdefault(key, t + at)
    if not np.all(good):
        i = int(np.nonzero(~good)[0][0])
        p = poses[i]
        where = "the start" if i == 0 else ("the end" if i == n else f"{100 * S[i]:.0f}% of the way")
        problems.append(f"the arm cannot do this move: at {where} (X{p[0]:.0f} Y{p[1]:.0f}, {p[2]:.0f} mm above the "
                        f"sheet) the cup is {why[i]}")
    problems.extend(joint_probs.values())
    if len(qs) == 0:
        return MoveCheck(False, -INF, problems or ["nothing reachable along the move"], warnings, []), []

    # ---- capsules for every reachable sample
    A, B, Rr, names, under = _arm_arrays_batch(qs, held, geom)    # (S, C, 3) x2, (C,), names, (C,)
    Sv = S[ok_idx]
    Pv = poses[ok_idx]
    nS, nC = A.shape[0], A.shape[1]
    # growth: half the largest end-point move to a neighbouring sample (+0.5 mm for the arc between samples)
    infl = np.zeros((nS, nC))
    if nS > 1:
        mv = np.maximum(np.linalg.norm(np.diff(A, axis=0), axis=-1), np.linalg.norm(np.diff(B, axis=0), axis=-1))
        mv = mv / 2.0 + 0.5
        infl[:-1] = np.maximum(infl[:-1], mv)
        infl[1:] = np.maximum(infl[1:], mv)
    nm = np.array(names)
    is_cup = nm == "cup"
    is_held = np.array([_is_held(x) for x in names], bool)
    is_toolish = np.isin(nm, TOOL_PARTS + ("wrist",)) | is_held
    is_basecol = nm == "base column"

    # ---- contact zone
    zone = np.zeros(nS, bool)
    contact_part = np.zeros(nC, bool)
    allow = 0.0
    if contact is not None:
        contact_part = is_cup if contact == "pick" else is_held
        allow = float(cfg["press_allow_mm"] if contact == "pick" else cfg["place_allow_mm"])
        if contact == "place" and not is_held.any():
            warnings.append("asked for a place but nothing is held: no contact allowed")
        if not ignore and contact == "pick":
            warnings.append("asked for a pick but nothing is marked to be touched: the cup may not touch anything")
        side = float(np.linalg.norm(dxyz[:2]))
        if n == 0:
            zone[:] = True
        elif side > cfg["contact_max_sideways_mm"]:
            warnings.append(f"a {contact} may only touch on a straight up/down move (this one moves {side:.0f} mm "
                            f"sideways): no contact allowed")
        else:
            low = min(a0[2], a1[2])
            zone = Pv[:, 2] <= low + cfg["contact_zone_mm"] + 1e-6

    clr_need = float(clearance_mm)
    rep = cfg["margin_report_mm"]
    sample_min = np.full(nS, INF)                # per sample: counted clearance (grown capsules)
    sample_raw = np.full(nS, INF)                # per sample: counted clearance at the sample itself
    sample_what = [("", "")] * nS
    # violations collected as arrays: sample, capsule, obstacle text, value, point, needed
    V_s, V_c, V_o, V_v, V_p, V_n = [], [], [], [], [], []

    def note(si, val, raw, part_idx, obs_names):
        """Fold per-pair clearances into the per-sample minimum."""
        if len(si) == 0:
            return
        order = _first_per_key(si, val)
        for k in order:
            s_ = int(si[k])
            if val[k] < sample_min[s_]:
                sample_min[s_] = float(val[k])
                sample_what[s_] = (names[int(part_idx[k])], obs_names[k])
        np.minimum.at(sample_raw, si, raw)

    def violate(si, ci, obs, val, pts, need):
        bad = val < need
        if np.any(bad):
            V_s.append(si[bad]), V_c.append(ci[bad]), V_v.append(val[bad]), V_p.append(pts[bad])
            V_n.append(np.broadcast_to(np.asarray(need, float), val.shape)[bad])
            V_o.extend([o for o, b in zip(obs, bad) if b])

    # ---- capsules vs prisms (obstacles, height map, unseen)
    unseen_hit = None
    prs = _world_prisms(world, ignore, cfg)
    if prs.rows:
        Q = prs.arrays()                                       # (P, 9)
        cat = np.array(prs.cat)
        lab = np.array(prs.labels, dtype=object)
        flatA, flatB = A.reshape(-1, 3), B.reshape(-1, 3)
        rad = np.broadcast_to(Rr[None, :], (nS, nC)).reshape(-1) + infl.reshape(-1)
        grow = (rad + clr_need + rep)[:, None]
        lo, hi = np.minimum(flatA, flatB) - grow, np.maximum(flatA, flatB) + grow
        bxy = np.where(Q[:, 8] > 0.5, Q[:, 5], np.hypot(Q[:, 5], Q[:, 6]))
        qlo = np.stack([Q[:, 0] - bxy, Q[:, 1] - bxy, Q[:, 2] - Q[:, 7]], 1)
        qhi = np.stack([Q[:, 0] + bxy, Q[:, 1] + bxy, Q[:, 2] + Q[:, 7]], 1)
        ov = np.ones((len(flatA), len(Q)), bool)
        for ax in range(3):
            ov &= (lo[:, None, ax] <= qhi[None, :, ax]) & (hi[:, None, ax] >= qlo[None, :, ax])
        ci_all = np.tile(np.arange(nC), nS)
        ov &= ~is_basecol[ci_all][:, None]
        ov &= ~((cat == "unseen")[None, :] & ~is_toolish[ci_all][:, None])
        I, J = np.nonzero(ov)
        if len(I):
            sdf, t = _seg_prism(flatA[I], flatB[I], Q[J])
            ci, si = ci_all[I], I // nC
            raw = sdf - Rr[ci]
            val = raw - infl.reshape(-1)[I]
            pts = flatA[I] + t[:, None] * (flatB[I] - flatA[I])
            cj = cat[J]
            obs = lab[J]
            # unseen areas: the tool may not pass through them below unseen_safe_h
            m = (cj == "unseen") & (val < 0)
            if np.any(m):
                k = int(np.nonzero(m)[0][np.argmin(val[m])])
                unseen_hit = (int(si[k]), int(ci[k]), pts[k])
            # ignored things touched by the cup / held object: contact rules, never counted as clearance
            mi = (cj == "ignored") & (is_cup[ci] | is_held[ci])
            in_contact = mi & contact_part[ci] & zone[si]
            if np.any(in_contact):
                depth = raw[in_contact] + under[ci[in_contact]]     # raw: on a straight down move the deepest
                violate(si[in_contact], ci[in_contact], obs[in_contact], depth, pts[in_contact], -allow)  # is a sample
            other = mi & ~in_contact
            if np.any(other):
                violate(si[other], ci[other], obs[other], val[other], pts[other], 0.0)
            # the rest of the robot may come close to an ignored thing (it is the target) but not touch it
            mo = (cj == "ignored") & ~(is_cup[ci] | is_held[ci])
            if np.any(mo):
                violate(si[mo], ci[mo], obs[mo], val[mo], pts[mo], 0.0)
            # everything else needs the full clearance
            mc = cj == "obstacle"
            if np.any(mc):
                note(si[mc], val[mc], raw[mc], ci[mc], obs[mc])
                violate(si[mc], ci[mc], obs[mc], val[mc], pts[mc], clr_need)

    # ---- table (sheet / plate / floor), by lowest point
    keep = ~is_basecol
    lo_xy = np.minimum(A[..., :2], B[..., :2]) - (Rr[None, :] + infl)[..., None]
    hi_xy = np.maximum(A[..., :2], B[..., :2]) + (Rr[None, :] + infl)[..., None]
    surf = _table_surface(lo_xy, hi_xy, cfg)                   # (S, C)
    lowest = np.minimum(A[..., 2], B[..., 2]) - Rr[None, :] - SHEET_Z_WORLD
    low_pt = np.where((A[..., 2] <= B[..., 2])[..., None], A, B)
    gap_raw = lowest - surf
    gap = gap_raw - infl
    s_idx, c_idx = np.meshgrid(np.arange(nS), np.arange(nC), indexing="ij")
    cupheld = (is_cup | is_held)[None, :] & np.ones((nS, 1), bool)
    # the cup / held object may touch the table (TOUCH2 h 0 = the cup on the sheet); a place may press into it
    real = gap_raw + under[None, :]
    need_t = np.where(contact_part[None, :] & zone[:, None] & (contact == "place"), -allow, -0.5)
    m = cupheld & keep[None, :]
    violate(s_idx[m], c_idx[m], ["the table"] * int(m.sum()), real[m], low_pt[m], need_t[m])
    m = ~cupheld & keep[None, :]
    note(s_idx[m], gap[m], gap_raw[m], c_idx[m], ["the table"] * int(m.sum()))
    violate(s_idx[m], c_idx[m], ["the table"] * int(m.sum()), gap[m], low_pt[m], clr_need)

    # ---- self-collision
    idx = {}
    for i, x in enumerate(names):
        idx.setdefault("held" if _is_held(x) else x, []).append(i)
    IA = np.array([i for a, b in SELF_PAIRS for i in idx.get(a, []) for _ in idx.get(b, [])], int)
    IB = np.array([j for a, b in SELF_PAIRS for _ in idx.get(a, []) for j in idx.get(b, [])], int)
    if len(IA):
        d, c1 = _seg_seg(A[:, IA], B[:, IA], A[:, IB], B[:, IB])          # (S, pairs)
        raw = d - Rr[IA][None, :] - Rr[IB][None, :]
        val = raw - infl[:, IA] - infl[:, IB]
        sI = np.repeat(np.arange(nS), len(IA))
        cI = np.tile(IA, nS)
        own = {"base column": "base", "shoulder": "shoulder (J2 housing)"}
        oth = ["the robot's own " + own.get(names[j], names[j]) for j in IB] * nS
        note(sI, val.reshape(-1), raw.reshape(-1), cI, oth)
        violate(sI, cI, oth, val.reshape(-1), c1.reshape(-1, 3), cfg["self_clearance_mm"])

    # ---- verdict
    hits: List[Hit] = []
    if V_s:
        vs, vc, vv = np.concatenate(V_s), np.concatenate(V_c), np.concatenate(V_v)
        vp, vn = np.concatenate(V_p), np.concatenate(V_n)
        vo = np.array(V_o, dtype=object)
        _, okey = np.unique(vo.astype(str), return_inverse=True)
        key = okey.reshape(-1) * (nC + 1) + vc
        worst_by_obs: Dict[str, tuple] = {}
        for k in _first_per_key(key, vv):
            pt = vp[k]
            h = (float(pt[0]), float(pt[1]), float(pt[2] - SHEET_Z_WORLD))
            hits.append(Hit(names[int(vc[k])], str(vo[k]), h, float(vv[k]), float(Sv[int(vs[k])])))
            if str(vo[k]) not in worst_by_obs or vv[k] < worst_by_obs[str(vo[k])][0]:
                worst_by_obs[str(vo[k])] = (float(vv[k]), k)
        for v_, k in sorted(worst_by_obs.values(), key=lambda t: t[0]):
            part, obs, s_ = _word(names[int(vc[k])]), str(vo[k]), Sv[int(vs[k])]
            pt = vp[k]
            where = f"near X{pt[0]:.0f} Y{pt[1]:.0f}, {pt[2] - SHEET_Z_WORLD:.0f} mm above the sheet, " \
                    f"{100 * s_:.0f}% of the way"
            if v_ < 0 and vn[k] >= 0:
                problems.append(f"the {part} would hit {obs} {where} ({-v_:.0f} mm into it)")
            elif vn[k] < 0:
                problems.append(f"the {part} would push {-v_:.0f} mm into {obs} {where} (at most {-vn[k]:.0f} "
                                f"allowed)")
            else:
                problems.append(f"the {part} would pass only {v_:.0f} mm from {obs} {where} (needs {vn[k]:.0f} mm)")
        hits.sort(key=lambda h: h.clearance_mm)
    if unseen_hit is not None:
        s_i, c_i, pt = unseen_hit
        txt = (f"the {_word(names[c_i])} would go below {cfg['unseen_safe_h']:.0f} mm over an area no camera could "
               f"see, near X{pt[0]:.0f} Y{pt[1]:.0f}, {100 * Sv[s_i]:.0f}% of the way")
        (problems if cfg["unseen_policy"] == "refuse" else warnings).append(txt)
    mn = float(np.min(sample_min)) if nS else INF
    if not problems and mn < clr_need + cfg["warn_extra_mm"]:
        k = int(np.argmin(sample_min))
        warnings.append(f"close: the {_word(sample_what[k][0])} passes {mn:.0f} mm from {sample_what[k][1]} "
                        f"{100 * Sv[k]:.0f}% of the way")
    profile = []
    if keep_profile:
        for i in range(nS):
            p = Pv[i]
            profile.append({"s": float(Sv[i]), "x": float(p[0]), "y": float(p[1]), "h": float(p[2]),
                            "angle": float(p[3]), "min_clearance_mm": float(sample_min[i]),
                            "raw_clearance_mm": float(sample_raw[i]), "part": sample_what[i][0],
                            "obstacle": sample_what[i][1], "growth_mm": float(infl[i].max()),
                            "joints": [round(float(v), 2) for v in K.urdf_to_pendant(qs[i])]})
    return MoveCheck(not problems, mn, problems, warnings, hits), profile


def check_move(p_from, p_to, world: World, held: HeldT = None, clearance_mm=15.0, ignore=(), step_mm=10.0,
               contact: Optional[str] = None, cfg: Optional[dict] = None, geom: Optional[dict] = None) -> MoveCheck:
    """Check one straight TOUCH2 move of the cup tip from p_from to p_to ([x, y, h, angle]).  ok False = refuse.
    min_clearance_mm: the smallest clearance of any part to any obstacle, the table or the robot itself (capsules
    grown to cover between samples; allowed contacts and unseen areas are left out)."""
    return _evaluate(p_from, p_to, world, held, clearance_mm, ignore, step_mm, contact, cfg, geom)[0]


def check_pose(cup_pose, world: World, held: HeldT = None, clearance_mm=15.0, ignore=(), contact: Optional[str] = None,
               cfg: Optional[dict] = None, geom: Optional[dict] = None) -> MoveCheck:
    """One still pose ([x, y, h, angle]).  `contact` (an addition to the spec): allow the pressed pick/place pose."""
    return _evaluate(cup_pose, cup_pose, world, held, clearance_mm, ignore, 10.0, contact, cfg, geom)[0]


def clearance_profile(p_from, p_to, world, held: HeldT = None, clearance_mm=15.0, ignore=(), step_mm=10.0,
                      contact=None, cfg=None, geom=None) -> List[dict]:
    """Per sample: s, x, y, h, angle, min_clearance_mm (grown capsules, what the verdict uses), raw_clearance_mm (at
    the sample itself), the closest part and obstacle, growth_mm, pendant joints.  Unreachable samples are left out.
    999 = nothing within clearance + 100 mm."""
    return _evaluate(p_from, p_to, world, held, clearance_mm, ignore, step_mm, contact, cfg, geom,
                     keep_profile=True)[1]
