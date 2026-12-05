"""Brick shuffle (5 Dec 2026): pick a brick where it was last put, put it at the next target pose (flange x, y and
wrist angle R[15]), park clear of the sheet, take both pole cameras' pictures, record the commanded pose as truth.

  brick_shuffle.py                         one step (T1: a 5 s countdown, then the arm moves only while the
                                           deadman is held; release it or e-stop to stop)
  brick_shuffle.py --steps N               N steps in a row in T1 (SHUFFLE_T1.bat), stopping at the first problem;
                                           records the session (capture: wrist video, robot pose, screens) unless
                                           --no-capture
  brick_shuffle.py --status                where the bricks are and what is next
  brick_shuffle.py --at X Y ANGLE          the moving brick is here (flange X, Y and wrist angle, set by hand)
  brick_shuffle.py --other-at X Y ANGLE    the OTHER brick (the one stacked on; never moved) is here;  --no-other
  brick_shuffle.py --look [--other]        find the brick with pole cameras A and B and set it (refuses unless the
                                           brick is found exactly once and the two cameras agree within 6 mm)
  --brick yellow_2x4 | khaki_tall_2x4      which brick moves (each kind keeps its own state file)
  --stack-on                               alternate: put the brick on top of the other one (same x, y, angle), then
                                           back on the sheet at the next target, and so on
  --press MM                               how far a stacked brick is pressed past seated (default 3)
  --no-live-guard                          real runs without realarm's --guard (the static checks still run)
  --clear-stopped                          a person has checked the cell after a stop: allow motion again

Every step: the plan (sideways moves and wrist turns only at the travel height; see build_plan) goes through these
checks BEFORE the dry run: the wrist-turn rule, the gap to the other brick, the footprint rule for a placeholder
handrail, and collide/guard.py check_plan (static model: poles, robot base, handrail, the tool and the held brick),
at travel heights 300, 350, 400 in turn: the lowest that passes is used and recorded.  A step no height makes safe is
skipped and recorded with the reasons; the next target is tried.  Then the dry run on the pretend controller, then the REAL run through realarm (the only way this
tool reaches the robot).  Any early stop: nothing more is sent, runs/brick_shuffle/STOPPED.txt says why and whether
the cup is still holding, and motion stays refused until --at / --look / --clear-stopped.
A runs/realarm/STOP file ends a loop between steps (realarm itself stops before its next move).
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import re
import subprocess
import sys
import time
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
PY = sys.executable

# ---------------------------------------------------------------------------------------------- settings (one place)
PARK_XY = (120.0, 440.0)          # park: flange X, Y off the sheet's +X side, wrist angle 0, at the travel height
TRAVEL_HEIGHTS = (300.0, 350.0, 400.0)   # travel AND park height (cup above the sheet): per step the lowest that
                                         # collide check_plan passes (TOUCH2 allows R[13] up to 500)
TURN_LOW_H = 200.0                # below this height (cup above the sheet) ...
TURN_LOW_MAX_DEG = 30.0           # ... no move may turn the wrist more than this
GRIP_PRESS = 10.0                 # mm the cup goes below a brick's top to grip it (bellows)
HOVER = 50.0                      # hover above the contact point before going straight down
RISE = 60.0                       # rise after the contact point
SPEED = 20.0                      # speed_pct (TOUCH2's own 100 mm/s x the pendant override decides on the arm)
STACK_PRESS = 3.0                 # see --press; conservative on purpose (issues #34 / #55: seating is not measured)
RAIL_MARGIN = 60.0                # while a handrail in collide/config.json is a PLACEHOLDER, the tool's plan-view
                                  # footprint (collide's tool geometry) keeps this far from it at any height
BRICK_GAP = 40.0                  # mm between brick footprints on the sheet (issue 21 config min_edge_gap_mm)
TRAVEL_CLEAR = 50.0               # held brick's bottom over anything on the sheet at the travel height
LOOK_MAX_DISAGREE = 6.0           # mm between camera A's and B's fit of the brick
# --look (CUPFIT, 5 Dec, the kit's vision on shuffle_00..06, rms 1.14 mm): look centre = flange + LOOK_BIAS_MM
# + Rot(R) * CUP_OFFSET with R = PR[21]'s R + R[15]; the long side's robot yaw = 139.1 + R[15] (= -40.9 mod 180)
BRICK_YAW_AT_WRIST0 = -40.9       # robot yaw of a brick's long side put down at R[15] = 0
LOOK_BIAS_MM = (-11.5, 0.9)       # constant robot-frame bias of the pole cameras' brick centre, mm
CUP_OFFSET = (-2.2, -3.6)         # flange axis -> cup centre at R = 0, robot mm (issue #58), turns with R
CAMS = "cam_a:1,cam_b:2"          # pole camera A = device 1, B = device 2 (realcam/cams.json, issue21/config.json)
KINDS = {"yellow_2x4": {"height": 37.34, "find": "D2", "short": "yellow",
                        "note": "top touched 12:53 (38.4 nominal)"},
         "khaki_tall_2x4": {"height": 76.8, "find": "D7", "short": "khaki",
                            "note": "nominal 76.8: not touched yet (--top MM with --at to set it)"}}
TARGETS = [(-300, 360, 0), (-80, 520, 90), (-250, 500, 45), (-120, 360, -60), (-330, 470, 30), (-60, 420, -30),
           (-200, 350, 75), (-190, 540, -80), (-280, 420, 60), (-100, 470, -45), (-166.4, 436.9, 0)]

D = os.path.join(ROOT, "runs", "brick_shuffle")
PICS = os.path.join(os.path.expanduser("~"), "arm_pictures")


# ---------------------------------------------------------------------------------------------- small helpers
def wrap180(a: float) -> float:
    return (float(a) + 180.0) % 360.0 - 180.0


def wrap_half(a: float) -> float:
    """An angle in (-90, 90]: a 2x4 brick looks the same every 180 deg."""
    v = (float(a) + 90.0) % 180.0 - 90.0
    return 90.0 if abs(v + 90.0) < 1e-9 else v


def rot(a_deg: float, v) -> Tuple[float, float]:
    c, s = math.cos(math.radians(a_deg)), math.sin(math.radians(a_deg))
    return c * v[0] - s * v[1], s * v[0] + c * v[1]


def footprint(x: float, y: float, angle: float, L: float = 128.0, W: float = 64.0):
    """Corners of a brick put down with the flange at (x, y) and the wrist at `angle` (robot mm)."""
    yaw = angle + BRICK_YAW_AT_WRIST0
    return [(x + px, y + py) for px, py in (rot(yaw, p) for p in ((-L / 2, -W / 2), (L / 2, -W / 2),
                                                                     (L / 2, W / 2), (-L / 2, W / 2)))]


def _seg_dist(p, a, b) -> float:
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def _inside(p, poly) -> bool:
    s = None
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        c = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(c) < 1e-9:
            continue
        if s is None:
            s = c > 0
        elif s != (c > 0):
            return False
    return True


def poly_gap(p1, p2) -> float:
    """Edge-to-edge distance between two convex polygons (0 when they touch or overlap)."""
    if any(_inside(p, p2) for p in p1) or any(_inside(p, p1) for p in p2):
        return 0.0
    d = min(_seg_dist(p, p2[i], p2[(i + 1) % len(p2)]) for p in p1 for i in range(len(p2)))
    return min(d, min(_seg_dist(p, p1[i], p1[(i + 1) % len(p1)]) for p in p2 for i in range(len(p1))))


def kit_cfg():
    from realarm import config as C
    return C.load()


def touch(cfg) -> dict:
    from realarm.config import touch_limits
    return touch_limits(cfg)


# ---------------------------------------------------------------------------------------------- state
def state_path(d: str, kind: str) -> str:
    return os.path.join(d, "state.json" if kind == "yellow_2x4" else f"state_{kind}.json")


def load_state(d: str, kind: str) -> Optional[dict]:
    """The moving brick's state.  yellow_2x4 starts from issue 21's touched yellow_1 brick the first time."""
    p = state_path(d, kind)
    if os.path.exists(p):
        with open(p, encoding="utf-8") as f:
            st = json.load(f)
    elif kind == "yellow_2x4" and os.path.exists(os.path.join(ROOT, "issue21", "session.json")):
        with open(os.path.join(ROOT, "issue21", "session.json"), encoding="utf-8") as f:
            b = json.load(f)["bricks"]["yellow_1"]["1"]
        st = {"kind": kind, "top_mm": round(float(b["height_mm"]), 2), "x": b["x"], "y": b["y"],
              "angle": float(b["angle"]), "k": 0, "from": f"issue 21 yellow_1 touch at {b['t']}"}
    else:
        return None
    st.setdefault("kind", kind)
    st.setdefault("top_mm", KINDS[kind]["height"])
    st.setdefault("level", 0)
    st.setdefault("k", 0)
    st.setdefault("n", st["k"])
    st.setdefault("other", None)
    return st


def save_state(d: str, st: dict) -> None:
    os.makedirs(d, exist_ok=True)
    p = state_path(d, st["kind"])
    with open(p + ".tmp", "w", encoding="utf-8") as f:
        json.dump(st, f, indent=1)
    os.replace(p + ".tmp", p)


def top_now(st: dict) -> float:
    """The moving brick's top face above the sheet where it is now."""
    base = float(st["other"]["top_mm"]) if st.get("level", 0) and st.get("other") else 0.0
    return base + float(st["top_mm"])


def append_record(d: str, rec: dict) -> None:
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "records.jsonl"), "a", encoding="utf-8") as f:
        f.write(json.dumps(rec) + "\n")


# ---------------------------------------------------------------------------------------------- the plan
def next_target(st: dict, stack_on: bool) -> dict:
    """{"x", "y", "angle", "level", "stack": bool, "k": target index or None}."""
    if stack_on and st.get("other") and not st.get("level", 0):
        o = st["other"]
        return {"x": float(o["x"]), "y": float(o["y"]), "angle": float(o["angle"]), "level": 1, "stack": True,
                "k": None}
    k = int(st["k"]) % len(TARGETS)
    x, y, a = TARGETS[k]
    return {"x": float(x), "y": float(y), "angle": float(a), "level": 0, "stack": False, "k": k}


def build_plan(st: dict, tgt: dict, name: str, z_ref: float = -325.0, press: float = STACK_PRESS,
               travel_h: float = TRAVEL_HEIGHTS[0]) -> dict:
    """One step, the wrist turned only at the travel height H (5 Dec 13:17 near miss: a 155 deg turn at 78 mm took
    the wrist camera to the handrail):  park at H (0 mm when already there) -> over the brick at H turned to the
    PICK angle -> pick (hover, down, grip, rise) -> straight up to H -> across at H turning to the TARGET angle ->
    place (hover, down, let go, rise) -> straight up to H -> park at H, wrist back to 0 up there."""
    H = float(travel_h)
    h = float(st["top_mm"])
    grip_h = top_now(st) - GRIP_PRESS
    if tgt["stack"]:
        place_h = float(st["other"]["top_mm"]) + h - GRIP_PRESS + 1.0 - float(press)
    else:
        place_h = h - GRIP_PRESS + 1.0
    px, py, pa = float(st["x"]), float(st["y"]), float(st["angle"])
    tx, ty, ta = tgt["x"], tgt["y"], tgt["angle"]
    kind = st["kind"]

    def z(hh):
        return round(z_ref + hh, 2)

    def mv(x, y, hh, a, note):
        return {"op": "move", "xyz_mm": [x, y, z(hh)], "yaw_deg": float(a), "speed_pct": SPEED, "note": note}

    on = "on the other brick" if tgt["stack"] else "on the sheet"
    steps = [
        mv(PARK_XY[0], PARK_XY[1], H, 0.0, f"park at {H:.0f} mm (0 mm if it is already there)"),
        mv(px, py, H, pa, f"over the brick at {H:.0f} mm, wrist turned to {pa:+.0f} up here"),
        {"op": "pick", "xyz_mm": [px, py, z(grip_h)], "yaw_deg": pa, "speed_pct": SPEED, "approach_mm": HOVER,
         "retreat_mm": RISE, "part": kind, "note": f"pick the {kind} (press {GRIP_PRESS:.0f} mm)"},
        mv(px, py, H, pa, f"straight up to {H:.0f} mm, wrist still {pa:+.0f}"),
        mv(tx, ty, H, ta, f"across at {H:.0f} mm, wrist turning to {ta:+.0f} up here"),
        {"op": "place", "xyz_mm": [tx, ty, z(place_h)], "yaw_deg": ta, "speed_pct": SPEED, "approach_mm": HOVER,
         "retreat_mm": RISE, "part": kind,
         "note": f"put it down {on} at ({tx:.0f}, {ty:.0f}), angle {ta:+.0f}"
                 + (f", pressed {press:.0f} mm" if tgt["stack"] else "")},
        mv(tx, ty, H, ta, f"straight up to {H:.0f} mm, wrist still {ta:+.0f}"),
        mv(PARK_XY[0], PARK_XY[1], H, 0.0, f"park off the sheet's +X side at {H:.0f} mm, wrist back to 0 up here"),
    ]
    return {"name": name, "source": "claude", "frame": "LR Mate world frame, mm, cup tip (x, y = flange)",
            "made_by": "tools/brick_shuffle.py", "steps": steps,
            "shuffle": {"kind": kind, "from": [px, py, pa, st.get("level", 0)], "to": [tx, ty, ta, tgt["level"]],
                        "grip_h": round(grip_h, 2), "place_h": round(place_h, 2), "stack": tgt["stack"],
                        "press_mm": float(press) if tgt["stack"] else 0.0, "travel_h": H}}


def plan_moves(plan: dict, cfg, start=None) -> List[dict]:
    """The plan's moves as the arm makes them (realarm's own expansion): [{"label", "h0", "a0", "h1", "a1"}] with
    h = cup height above the sheet and a = wrist angle (R[15]).  start: [x, y, h, angle] where the arm begins."""
    from realarm import plan as P
    from lab.precheck import TargetCheck
    tl = touch(cfg)
    zr, rr = float(tl["pr21_z"]), float(tl["pr21_wpr"][2])
    norm = P.normalise(plan, cfg["realarm"])
    prims = P.expand(norm["steps"], cfg, z_cap=TargetCheck(cfg, "touch").z_cap(), fixed_wpr=tl["pr21_wpr"],
                     yaw_on_fixed=True)
    out, cur = [], (None if start is None else [float(v) for v in start])
    for p in prims:
        if p.kind != "move":
            continue
        nxt = [p.pose[0], p.pose[1], p.pose[2] - zr, wrap180(p.pose[5] - rr)]
        if cur is not None:
            out.append({"label": p.label, "from": cur, "to": nxt, "h0": cur[2], "a0": cur[3], "h1": nxt[2],
                        "a1": nxt[3]})
        cur = nxt
    return out


def wrist_turn_problems(moves: List[dict]) -> List[str]:
    """No move may turn the wrist more than TURN_LOW_MAX_DEG with any part of it below TURN_LOW_H (a straight move's
    lowest point is one of its ends)."""
    out = []
    for m in moves:
        turn = abs(wrap180(m["a1"] - m["a0"]))
        low = min(m["h0"], m["h1"])
        if turn > TURN_LOW_MAX_DEG and low < TURN_LOW_H:
            out.append(f"{m['label']}: the wrist turns {turn:.0f} deg in one move only {low:.0f} mm above the sheet "
                       f"(limit {TURN_LOW_MAX_DEG:.0f} deg below {TURN_LOW_H:.0f} mm)")
    return out


def rails() -> List[dict]:
    """Handrails from collide/config.json guard.rails (the one place they are kept).  Raises if they cannot be
    read: a step is never checked against no rail at all."""
    try:
        from collide.guard import load_cfg
        rs = load_cfg().get("rails") or []
    except ImportError:
        with open(os.path.join(ROOT, "collide", "config.json"), encoding="utf-8") as f:
            rs = json.load(f)["guard"]["rails"]
    return [r for r in rs if r.get("enabled", True)]


def rail_shapes(r: dict) -> List[Tuple[str, list, float]]:
    """One handrail entry of collide/config.json as plan-view shapes: ("poly", corners, 0) for a 'box' and for each
    of its 'uprights', ("seg", [p0, p1], half width) for a 'bar'."""
    out = []
    if r.get("box"):
        (x0, x1), (y0, y1) = r["box"]["x"], r["box"]["y"]
        out.append(("poly", [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], 0.0))
    if r.get("p0") is not None and r.get("p1") is not None:
        out.append(("seg", [tuple(r["p0"]), tuple(r["p1"])], float(r.get("dia", 40.0)) / 2.0))
    if r.get("axis"):                     # a measured tube: two axis points, extended along X over x_range
        (ax, ay, _), (bx, by, _) = r["axis"][0], r["axis"][1]
        x0, x1 = r.get("x_range", [min(ax, bx), max(ax, bx)])
        k = 0.0 if bx == ax else (by - ay) / (bx - ax)
        half = float(r.get("dia", 40.0)) / 2.0 + float(r.get("unc_y_mm", 0.0))
        out.append(("seg", [(x0, ay + k * (x0 - ax)), (x1, ay + k * (x1 - ax))], half))
    for u in r.get("uprights") or []:
        sx, sy = u["size"]
        yaw = float(u.get("yaw_deg", 0.0))
        out.append(("poly", [(u["x"] + px, u["y"] + py) for px, py in
                             (rot(yaw, q) for q in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2),
                                                    (-sx / 2, sy / 2)))], 0.0))
    return out


def rail_distance(x: float, y: float, r: dict) -> float:
    """Plan-view distance from (x, y) to the nearest part of one handrail entry (0 inside it).  Every height counts:
    at 13:17 the wrist camera went under the handle."""
    best = math.inf
    for kind, pts, half in rail_shapes(r):
        if kind == "seg":
            best = min(best, max(0.0, _seg_dist((x, y), pts[0], pts[1]) - half))
        elif _inside((x, y), pts):
            return 0.0
        else:
            best = min(best, min(_seg_dist((x, y), pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))))
    return best


def tool_reach() -> float:
    """How far the tool (bar, wrist camera) reaches from the flange axis in plan view, from collide's tool geometry
    (collide/model.py TOOL_GEOM with collide/config.json "tool")."""
    from collide import guard as G
    from collide import model as M
    g = G._merge(dict(M.TOOL_GEOM), dict(G.load_cfg().get("tool") or {}))
    cam, bar = g["camera"], g["bar"]
    return max(bar["length"] / 2.0 + bar["width"] / 2.0,
               math.hypot(cam["u"], cam["width"] / 2.0) + float(cam.get("r", 0.0)))


def rail_problems(x: float, y: float, what: str, rail_list: Optional[List[dict]] = None,
                  reach: Optional[float] = None) -> List[str]:
    """The footprint rule for PLACEHOLDER handrails only (until RAIL's numbers are in): a measured rail is left to
    check_plan, which knows its height."""
    out = []
    for r in (rails() if rail_list is None else rail_list):
        if not r.get("placeholder"):
            continue
        rr = tool_reach() if reach is None else reach
        d = rail_distance(x, y, r) - rr
        if d < RAIL_MARGIN:
            out.append(f"{what} at ({x:.0f}, {y:.0f}): the tool (up to {rr:.0f} mm round the flange) would "
                       f"come {max(d, 0.0):.0f} mm from {r.get('label', 'the handrail')} (keep {RAIL_MARGIN:.0f})")
    return out


def gap_problems(st: dict, tgt: dict) -> List[str]:
    o = st.get("other")
    if not o or tgt["stack"]:
        return []
    g = poly_gap(footprint(tgt["x"], tgt["y"], tgt["angle"]), footprint(o["x"], o["y"], o["angle"]))
    if g < BRICK_GAP:
        return [f"the target ({tgt['x']:.0f}, {tgt['y']:.0f}) is {g:.0f} mm from the other brick "
                f"(keep {BRICK_GAP:.0f})"]
    return []


def height_problems(st: dict, tgt: dict, plan: dict) -> List[str]:
    """Hover and rise stay well under the travel height; the held brick clears everything up there; R[13] 0..500."""
    sh = plan["shuffle"]
    out = []
    tops = [top_now(st)] + ([float(st["other"]["top_mm"])] if st.get("other") else [])
    if tgt["stack"]:
        tops.append(float(st["other"]["top_mm"]) + float(st["top_mm"]))
    H = float(sh["travel_h"])
    for what, hh in (("pick", sh["grip_h"]), ("place", sh["place_h"])):
        if hh < 0.0:
            out.append(f"{what} contact {hh:.0f} mm is below the sheet")
        if hh + max(HOVER, RISE) > H - 20.0:
            out.append(f"{what} hover / rise at {hh + max(HOVER, RISE):.0f} mm is too close to the {H:.0f} mm "
                       f"travel height")
    bottom = H - float(st["top_mm"])
    if bottom < max(tops) + TRAVEL_CLEAR:
        out.append(f"at {H:.0f} mm the held brick's bottom ({bottom:.0f}) clears the tallest thing "
                   f"({max(tops):.0f}) by less than {TRAVEL_CLEAR:.0f} mm")
    if H > 500.0:
        out.append("travel height above TOUCH2's R[13] 500")
    return out


def guard_check(plan_path: str, cfg, st: dict, start: Optional[List[float]] = None) -> List[str]:
    """collide/guard.py check_plan from where the arm is (park at the last travel height) against the static model
    (poles, robot base, handrail, tool, held brick) and, when there is one, the same with the other brick standing
    on the sheet.  Without guard.py: the exit status of `python -m collide check PLAN` (0 = clear)."""
    start = start or park_pose(st)
    try:
        from collide import guard as G
    except ImportError:
        p = subprocess.run([PY, "-m", "collide", "check", plan_path, "--start", ",".join(f"{v:g}" for v in start)],
                           cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        return [] if p.returncode == 0 else [f"python -m collide check refused it: {p.stdout.strip()[-300:]}"]
    r = G.check_plan(plan_path, start=start, cfg=cfg)
    probs = list(r["refusals"])
    o = st.get("other")
    if o:
        probs += _other_brick_check(G, plan_path, cfg, start, o, lifted_off=bool(st.get("level", 0)))
    return probs


def park_pose(st: dict) -> List[float]:
    """Where the last finished step left the arm: [x, y, h, angle]."""
    return [PARK_XY[0], PARK_XY[1], float(st.get("park_h", TRAVEL_HEIGHTS[0])), 0.0]


def _other_brick_check(G, plan_path, cfg, start, o, lifted_off: bool = False) -> List[str]:
    """The guard's static model plus the other brick as an obstacle (the place onto it may touch it; so may the pick
    of a brick sitting on it, lifted_off: its descend and rise)."""
    import copy
    from collide.types import Obstacle
    from realarm import plan as RP
    from realarm.validate import validate
    tl = touch(cfg)
    gc = G.load_cfg(G.settings_block(cfg))
    ob = Obstacle("brick", float(o["x"]), float(o["y"]), (128.0, 64.0), 0.0, float(o["top_mm"]),
                  yaw_deg=float(o["angle"]) + BRICK_YAW_AT_WRIST0, label="the other brick", source="plan")
    g = G.Guard(cfg, gc, static=G.static_obstacles(gc, G.model_cfg(gc)) + [ob], name="shuffle_other")
    cfg2 = copy.deepcopy(cfg)
    cfg2["realarm"]["collide"] = dict(cfg2["realarm"].get("collide") or {}, static_check=False)
    pose = [start[0], start[1], start[2] + float(tl["pr21_z"]), -180.0, 0.0, float(tl["pr21_wpr"][2]) + start[3]]
    rep = validate(RP.load(plan_path), cfg2, profile="touch", start_pose=pose)
    return [f"#{m['i'] + 1} {m['label']} (with the other brick): {p}" for m in g.preflight(rep["prims"], pose)
            for p in m["problems"]
            if not (lifted_off and str(m["label"]).startswith(("pick: descend", "pick: rise")) and "other brick" in p)]


def target_problems(st: dict, tgt: dict) -> List[str]:
    """The checks that do not depend on the travel height."""
    return (rail_problems(st["x"], st["y"], "the pick") + rail_problems(tgt["x"], tgt["y"], "the target")
            + gap_problems(st, tgt))


def check_step(plan: dict, plan_path: str, st: dict, tgt: dict, cfg) -> List[str]:
    """Everything that refuses a step (at the plan's travel height) before its dry run.  [] = clear."""
    probs = target_problems(st, tgt) + height_problems(st, tgt, plan)
    probs += wrist_turn_problems(plan_moves(plan, cfg, start=park_pose(st)))
    if not probs:
        probs += guard_check(plan_path, cfg, st)
    return probs


def choose_height(st: dict, tgt: dict, name: str, plan_path: str, cfg, press: float = STACK_PRESS):
    """(plan, None) at the lowest travel height that passes every check, written to plan_path; or (None, reasons
    per height tried)."""
    first = target_problems(st, tgt)
    if first:
        return None, {"any height": first}
    tried = {}
    for H in TRAVEL_HEIGHTS:
        plan = build_plan(st, tgt, name, z_ref=float(touch(cfg)["pr21_z"]), press=press, travel_h=H)
        with open(plan_path, "w", encoding="utf-8") as f:
            json.dump(plan, f, indent=1)
        probs = check_step(plan, plan_path, st, tgt, cfg)
        if not probs:
            plan["shuffle"]["heights_refused"] = tried
            with open(plan_path, "w", encoding="utf-8") as f:
                json.dump(plan, f, indent=1)
            return plan, None
        tried[f"{H:.0f}"] = probs
    return None, tried


# ---------------------------------------------------------------------------------------------- the outside world
def _console(cmd, cwd=ROOT, env=None) -> Tuple[int, bool]:
    """Run a command on this console (it needs the real terminal).  Ctrl+C reaches it too: wait for it to finish
    its own clean-up instead of killing it.  Returns (exit code, interrupted)."""
    p = subprocess.Popen(cmd, cwd=cwd, env=env)
    hit = False
    t_hit = None
    while True:
        try:
            rc = p.wait(timeout=0.5)
            return rc, hit
        except subprocess.TimeoutExpired:
            if hit and time.monotonic() - t_hit > 60.0:
                p.kill()
                return p.wait(), hit
        except KeyboardInterrupt:
            if not hit:
                hit, t_hit = True, time.monotonic()


def newest_real_folder(name: str, since: float) -> Optional[str]:
    safe = re.sub(r"[^A-Za-z0-9_.-]+", "_", name)[:40]
    c = [p for p in glob.glob(os.path.join(ROOT, "runs", "realarm", f"*_REAL_{safe}*"))
         if os.path.isdir(p) and os.path.getmtime(p) >= since - 2.0]
    return max(c, key=os.path.getmtime) if c else None


def default_dryrun(plan_path: str) -> Tuple[bool, str]:
    p = subprocess.run([PY, "-m", "realarm", "dryrun", plan_path], cwd=ROOT, stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, text=True)
    return p.returncode == 0, p.stdout


def default_real(plan_path: str, name: str, live_guard: bool = True) -> Tuple[int, Optional[str], bool]:
    """The REAL run, exactly as a person starts it (realarm checks every gate itself).  (exit code, its log folder,
    interrupted).  Exit 3 = refused by a gate before anything was sent."""
    t0 = time.time()
    cmd = [PY, "-m", "realarm", "run", plan_path, "--real", "--deadman-start", "--vacuum", "none",
           "--guard" if live_guard else "--no-guard"]
    rc, hit = _console(cmd)
    return rc, newest_real_folder(name, t0), hit


def default_snap(shot: str, out_dir: Optional[str] = None) -> int:
    cmd = [PY, os.path.join(ROOT, "issue21", "snap.py"), shot, CAMS] + (["--out", out_dir] if out_dir else [])
    return subprocess.call(cmd, cwd=ROOT)


@dataclass
class Ctx:
    """Where things go and how the outside world is reached (tests replace the callables and folders)."""
    d: str = D
    pics: str = PICS
    stop_file: str = ""
    dryrun: Callable = default_dryrun
    real: Callable = default_real
    snap: Callable = None
    out: Callable = print
    read: Callable = input
    cfg: dict = None
    capture: object = None

    def __post_init__(self):
        if not self.stop_file:
            from realarm.runner import STOP_FILE
            self.stop_file = STOP_FILE
        if self.snap is None:
            self.snap = lambda shot: default_snap(shot, None if self.pics == PICS else self.pics)
        if self.cfg is None:
            self.cfg = kit_cfg()


# ---------------------------------------------------------------------------------------------- after a run
def cup_state(folder: Optional[str], plan: dict, cfg) -> dict:
    """What the cup is doing after a real run, from its log: TOUCH2 switches the valves only when a move ARRIVES,
    so the valve follows the R[14] of the last move that was read back.  last_written: the R[14] sent with the last
    move, which may not have arrived."""
    res = {"holding": None, "valve_r14": None, "last_written_r14": None, "log": folder}
    if not folder:
        return res
    evs = []
    for p in [os.path.join(folder, "log.jsonl")] + sorted(glob.glob(os.path.join(folder, "attempt_*", "log.jsonl"))):
        if os.path.exists(p):
            with open(p, encoding="utf-8") as f:
                for line in f:
                    try:
                        evs.append(json.loads(line))
                    except ValueError:
                        pass
    arrived, last_send, after = None, None, False
    for e in evs:
        if e.get("kind") in ("readback", "cup_v2") and "R14" in e:
            arrived, after = int(e["R14"]), True
        elif e.get("kind") == "send":
            last_send, after = e.get("step"), False
    res["valve_r14"] = arrived
    written = arrived
    if last_send is not None and not after:
        from realarm.validate import validate
        ran = os.path.join(folder, "plan.json")
        if os.path.exists(ran):                           # the plan exactly as that run had it
            with open(ran, encoding="utf-8") as f:
                plan = json.load(f)
        rows = validate(plan, cfg, profile="touch")["prims"]
        nxt = next((r for r in rows if r["i"] == last_send + 1), None)
        cur = next((r for r in rows if r["i"] == last_send), None)
        if cur is not None and cur.get("contact") and nxt is not None and nxt["kind"] == "vacuum":
            written = 1 if nxt["vacuum"] else 2
    res["last_written_r14"] = written
    res["holding"] = None if arrived is None else arrived == 1
    return res


def stopped_paths(d: str) -> Tuple[str, str]:
    return os.path.join(d, "STOPPED.txt"), os.path.join(d, "STOPPED.json")


def write_stopped(ctx: Ctx, reason: str, clean: bool, st: Optional[dict], cup: Optional[dict] = None,
                  step: Optional[dict] = None) -> str:
    """runs/brick_shuffle/STOPPED.txt (people) + STOPPED.json (this tool).  clean = the arm is parked, the cup is
    off and the brick is where the state says: motion may carry on after realarm's STOP is cleared."""
    txt_p, js_p = stopped_paths(ctx.d)
    os.makedirs(ctx.d, exist_ok=True)
    cup = cup or {}
    h = cup.get("holding")
    if clean:
        hold = "no (the last step finished: cup off)"
    elif h is None:
        hold = "NOT KNOWN (no move of this step was read back)" if cup.get("log") else "NOT KNOWN (no run log)"
    else:
        hold = "YES, the cup is still holding the brick" if h else "no"
    lines = [f"Brick shuffle STOPPED {time.strftime('%Y-%m-%d %H:%M:%S')}",
             f"reason: {reason}",
             f"cup holding: {hold}",
             f"last R[14] written: {cup.get('last_written_r14', 'n/a')} (0 off, 1 grip, 2 let go); valve follows the "
             f"last move that arrived: R[14] {cup.get('valve_r14', 'n/a')}",
             f"brick (state, NOT advanced): {None if st is None else [st['x'], st['y'], st['angle'], st.get('level', 0)]}",
             f"step: {json.dumps(step) if step else '-'}",
             f"real run log: {cup.get('log') or '-'}",
             "",
             "Nothing more was sent and nothing will be retried."]
    if clean:
        lines += ["The arm is where the last finished step left it (parked, cup off) and the brick is where the state",
                  "says.  If realarm's STOP is set: python -m realarm clear-stop, then start again."]
    else:
        lines += ["scripts\\CUP_OFF.bat switches suction off where the arm is (drops what it holds).",
                  "Then: park the arm (120, 440, 300 to 400 mm up, wrist 0), put the brick down, and set it with",
                  "  SHUFFLE_ONE.bat --at X Y ANGLE   or   SHUFFLE_LOOK.bat   (either clears this stop),",
                  "  or SHUFFLE_ONE.bat --clear-stopped if the state above is right."]
    with open(txt_p, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    with open(js_p, "w", encoding="utf-8") as f:
        json.dump({"t": time.strftime("%Y-%m-%d %H:%M:%S"), "reason": reason, "clean": bool(clean), "cup": cup,
                   "step": step}, f, indent=1)
    return txt_p


def stopped_block(ctx: Ctx) -> Optional[str]:
    """A reason motion is refused (an unclean stop not cleared yet), or None.  A clean stop file is archived."""
    txt_p, js_p = stopped_paths(ctx.d)
    if not os.path.exists(txt_p):
        return None
    try:
        with open(js_p, encoding="utf-8") as f:
            info = json.load(f)
    except (OSError, ValueError):
        info = {"clean": False, "reason": "STOPPED.txt without STOPPED.json"}
    if not info.get("clean"):
        return (f"an earlier stop is not cleared ({info.get('reason')}): read {txt_p}, then --at / --look / "
                f"--clear-stopped")
    clear_stopped(ctx)
    return None


def clear_stopped(ctx: Ctx) -> bool:
    txt_p, js_p = stopped_paths(ctx.d)
    if not os.path.exists(txt_p):
        return False
    arch = os.path.join(ctx.d, "stopped")
    os.makedirs(arch, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    for p in (txt_p, js_p):
        if os.path.exists(p):
            os.replace(p, os.path.join(arch, f"{stamp}_{os.path.basename(p)}"))
    return True


# ---------------------------------------------------------------------------------------------- pictures
def shot_name(st: dict, tgt: dict) -> str:
    s = KINDS[st["kind"]]["short"]
    o = st.get("other")
    if tgt["level"] == 1:
        pre = "tower_2"
    elif o:
        pre = f"{s}_2" if o.get("kind") == st["kind"] else "pair"
    else:
        pre = "shuffle" if st["kind"] == "yellow_2x4" else f"{s}_1"
    return f"{pre}_{int(st['n']):02d}"


HOW = ("commanded place pose R[11], R[12], R[15]. x, y are the FLANGE (tool 1 is the flange); the brick centre is the "
       "cup, which sits a few mm off the flange axis (issue #58), so centre = (x, y) + Rot(R) * cup offset. The brick "
       "was picked with the same flange pose and wrist angle it was put down with, so the offset is the same at pick "
       "and place. angle = R[15]; R = 39.125 + angle. top_mm = its top face above the sheet.")


def brick_rows(st: dict, tgt: dict, r_ref: float) -> List[dict]:
    rows = []
    o = st.get("other")
    if o:
        rows.append({"kind": o["kind"], "level": 0, "x": o["x"], "y": o["y"], "angle": float(o["angle"]),
                     "r": round(r_ref + float(o["angle"]), 3), "top_mm": round(float(o["top_mm"]), 2),
                     "height_mm": round(float(o["top_mm"]), 2), "moved": False,
                     "frame": "x, y are the FLANGE (tool 1); brick centre = flange + Rot(r) * cup offset (#58)",
                     "how": f"the other brick: {o.get('from', 'set by hand')}; not moved"})
    base = float(o["top_mm"]) if (o and tgt["level"] == 1) else 0.0
    rows.append({"kind": st["kind"], "level": tgt["level"], "x": tgt["x"], "y": tgt["y"], "angle": tgt["angle"],
                 "r": round(r_ref + tgt["angle"], 3), "top_mm": round(base + float(st["top_mm"]), 2),
                 "height_mm": round(float(st["top_mm"]), 2), "moved": True,
                 "frame": "x, y are the FLANGE (tool 1) at the place; brick centre = flange + Rot(r) * cup offset (#58)",
                 "how": HOW, "picked_from": {"x": st["x"], "y": st["y"], "angle": st["angle"],
                                             "level": st.get("level", 0)}})
    return rows


def write_positions(ctx: Ctx, shot: str, rec: dict, park_h: float) -> str:
    """<pictures>/<shot>_positions.json in the same format as the arm-log fixtures (positions.json)."""
    lock, log = {}, []
    try:
        with open(os.path.join(ctx.pics, "colour_lock.json"), encoding="utf-8") as f:
            lock = json.load(f)
    except (OSError, ValueError):
        pass
    try:
        with open(os.path.join(ctx.pics, "snap_log.jsonl"), encoding="utf-8") as f:
            log = [json.loads(x) for x in f if x.strip()]
    except (OSError, ValueError):
        pass
    cl = [dict(x, file=str(x.get("file", "")).replace(shot + "_", "")) for x in log if x.get("shot") == shot][-2:]
    pos = {"shot": shot, "taken": rec["t"] + " (Sydney)", "cameras": {"cam_a": 1, "cam_b": 2},
           "settings": {"size": [1920, 1080], "focus": 0, "auto_white_balance": "off", "auto_exposure": "off",
                        "white_balance_k": {k: v.get("wb_k") for k, v in lock.items()},
                        "exposure": {k: v.get("exposure") for k, v in lock.items()},
                        "gain": {k: v.get("gain") for k, v in lock.items()}},
           "arm": f"parked at flange ({PARK_XY[0]:.0f}, {PARK_XY[1]:.0f}), cup {park_h:.0f} mm above the sheet, wrist angle 0",
           "bricks": rec["bricks"], "robot_run": rec["plan"], "camera_log": cl}
    os.makedirs(ctx.pics, exist_ok=True)
    p = os.path.join(ctx.pics, f"{shot}_positions.json")
    with open(p, "w", encoding="utf-8") as f:
        json.dump(pos, f, indent=1)
    return p


# ---------------------------------------------------------------------------------------------- one step
def one_step(ctx: Ctx, kind: str, stack_on: bool = False, press: float = STACK_PRESS) -> dict:
    """{"result": "done" | "skipped" | "stopped" | "refused" | "nothing", "reason", ...}.  Never retries."""
    out = ctx.out
    st = load_state(ctx.d, kind)
    if st is None or st.get("x") is None:
        return {"result": "nothing", "reason": f"no pose for the {kind}: set it with --at X Y ANGLE or --look",
                "clean": True}
    tgt = next_target(st, stack_on)
    shot = shot_name(st, tgt)
    name = f"brick shuffle {shot}"
    os.makedirs(ctx.d, exist_ok=True)
    plan_path = os.path.join(ctx.d, f"{shot}.json")
    rec = {"t": time.strftime("%Y-%m-%d %H:%M:%S"), "kind": kind, "k": tgt["k"], "plan": os.path.basename(plan_path),
           "from": {"x": st["x"], "y": st["y"], "angle": st["angle"], "level": st.get("level", 0)},
           "to": {"x": tgt["x"], "y": tgt["y"], "angle": tgt["angle"], "level": tgt["level"]}}
    out(f"{shot}: {kind} ({st['x']}, {st['y']}, {st['angle']:+.0f}, level {st.get('level', 0)}) -> "
        f"({tgt['x']:.1f}, {tgt['y']:.1f}, {tgt['angle']:+.0f}, level {tgt['level']})")

    def skip(why: List[str], stage: str):
        rec.update(skipped=True, stage=stage, reason=why)
        append_record(ctx.d, rec)
        out(f"   SKIPPED ({stage}): " + "; ".join(why[:4]))
        if tgt["k"] is not None:
            st["k"] = int(st["k"]) + 1
            save_state(ctx.d, st)
            return {"result": "skipped", "reason": why, "stage": stage}
        return {"result": "nothing", "reason": f"the stack on the other brick is refused ({stage}): "
                                               + "; ".join(why[:2]), "clean": True}

    plan, refused = choose_height(st, tgt, name, plan_path, ctx.cfg, press)
    if plan is None:
        flat = [f"{h} mm: {p}" if h != "any height" else p for h, ps in refused.items() for p in ps[:3]]
        rec["heights_refused"] = refused
        return skip(flat, "checks")
    H = plan["shuffle"]["travel_h"]
    rec.update(travel_h=H, heights_refused=plan["shuffle"]["heights_refused"])
    out(f"   travel height {H:.0f} mm" + ("" if H == TRAVEL_HEIGHTS[0] else
                                           f" ({', '.join(plan['shuffle']['heights_refused'])} mm refused)"))
    ok, txt = ctx.dryrun(plan_path)
    out("   " + "\n   ".join((txt or "").strip().splitlines()[-4:]))
    if not ok:
        return skip([f"dry run failed: {(txt or '').strip().splitlines()[0] if txt else '?'}"], "dry run")
    rc, folder, hit = ctx.real(plan_path, name)
    rec.update(run_exit=rc, run_log=folder)
    if rc != 0:
        clean = rc == 3 and not hit
        cup = cup_state(folder, plan, ctx.cfg)
        why = ("refused by realarm before anything was sent" if clean else
               "Ctrl+C during the real run" if hit else "the real run stopped early")
        rec.update(note=f"{why}: brick position unknown; state NOT advanced" if not clean else why, cup=cup)
        append_record(ctx.d, rec)
        return {"result": "stopped", "reason": f"{why} (exit {rc})", "clean": clean, "cup": cup, "st": st,
                "step": {"shot": shot, "plan": plan_path, "from": rec["from"], "to": rec["to"]},
                "interrupted": hit}
    rc_snap = ctx.snap(shot)
    r_ref = float(touch(ctx.cfg)["pr21_wpr"][2])
    rec.update(shot=shot, snap_exit=rc_snap, bricks=brick_rows(st, tgt, r_ref),
               truth={"kind": kind, "level": tgt["level"], "x": tgt["x"], "y": tgt["y"], "angle": tgt["angle"],
                      "top_mm": round(top_now({**st, "level": tgt["level"]}), 2),
                      "height_mm": round(float(st["top_mm"]), 2), "how": HOW})
    if rc_snap == 1:
        rec["note"] = "pictures failed (see the snap output): the brick moved; state advanced"
        out("   !! pictures failed: the brick did move, carrying on")
    append_record(ctx.d, rec)
    try:
        rec["positions"] = write_positions(ctx, shot, rec, H)
    except OSError as e:
        out(f"   !! could not write {shot}_positions.json: {e}")
    st.update(x=tgt["x"], y=tgt["y"], angle=tgt["angle"], level=tgt["level"], n=int(st["n"]) + 1, park_h=H)
    if tgt["k"] is not None:
        st["k"] = int(st["k"]) + 1
    save_state(ctx.d, st)
    out(f"   done: {shot}; brick now at ({tgt['x']}, {tgt['y']}, {tgt['angle']:+.0f}, level {tgt['level']})")
    return {"result": "done", "shot": shot, "snap_exit": rc_snap}


# ---------------------------------------------------------------------------------------------- capture
class Capture:
    """The whole run recorded by the kit's capture/ package in its own process: the WRIST camera only
    (pole cameras A and B stay free for issue21/snap.py: DirectShow is exclusive), the robot pose read-only at 4 Hz
    and screen grabs.  A settings file written for this run (CAPTURE_CONFIG) pins the roles and the rate."""

    def __init__(self, d: str, label: str = "shuffle_t1", roles=("wrist",), hz: float = 4.0,
                 cmd: Optional[List[str]] = None, env: Optional[dict] = None, robot_host: Optional[str] = None,
                 out=print, start_wait_s: float = 30.0):
        self.d, self.label, self.roles, self.hz = d, label, list(roles), float(hz)
        self.cmd, self.extra_env, self.robot_host, self.out = cmd, env or {}, robot_host, out
        self.start_wait_s = start_wait_s
        self.proc = None
        self.folder = None
        self.log_path = os.path.join(d, f"capture_{time.strftime('%Y%m%d_%H%M%S')}.txt")

    def _env(self) -> dict:
        return dict(os.environ, **self.extra_env)

    def _settings(self) -> str:
        from capture import settings as S
        os.environ.update({k: v for k, v in self.extra_env.items() if k in ("CAPTURE_ROOT", "CAPTURE_RUNS")})
        c = S.load()
        c["record"]["roles"] = list(self.roles)
        c["robot"]["hz"] = self.hz
        if self.robot_host:
            c["robot"]["host"] = self.robot_host
        p = os.path.join(self.d, "capture_settings.json")
        os.makedirs(self.d, exist_ok=True)
        with open(p, "w", encoding="utf-8") as f:
            json.dump(c, f, indent=1)
        return p

    def command(self) -> List[str]:
        return self.cmd or [PY, "-m", "capture", "record", "--label", self.label, "--roles", ",".join(self.roles)]

    def _root(self) -> str:
        return self.extra_env.get("CAPTURE_ROOT") or os.path.join(ROOT, "runs", "capture")

    def start(self) -> bool:
        env = self._env()
        env["CAPTURE_CONFIG"] = self._settings()
        root = self._root()
        stop = os.path.join(root, "STOP")
        if os.path.exists(stop):
            os.remove(stop)
        self._fh = open(self.log_path, "a", encoding="utf-8")
        self.proc = subprocess.Popen(self.command(), cwd=ROOT, env=env, stdin=subprocess.DEVNULL, stdout=self._fh,
                                     stderr=subprocess.STDOUT)
        act = os.path.join(root, f"ACTIVE_{self.proc.pid}.json")
        t0 = time.monotonic()
        while time.monotonic() - t0 < self.start_wait_s and self.proc.poll() is None:
            if os.path.exists(act):
                try:
                    with open(act, encoding="utf-8") as f:
                        self.folder = json.load(f).get("session")
                except (OSError, ValueError):
                    pass
                if self.folder:
                    break
            time.sleep(0.2)
        if self.folder:
            self.out(f"recording ({','.join(self.roles)} + robot {self.hz:g} Hz + screens): {self.folder}")
            return True
        self.out(f"!! capture did not start (see {self.log_path}); carrying on without the recording")
        return False

    def stop(self, wait_s: float = 60.0) -> dict:
        res = {"folder": self.folder, "complete": False, "exit": None}
        if self.proc is None:
            return res
        root = self._root()
        os.makedirs(root, exist_ok=True)
        if self.proc.poll() is None:
            with open(os.path.join(root, "STOP"), "w", encoding="utf-8") as f:
                f.write(time.strftime("%Y-%m-%d %H:%M:%S") + " brick_shuffle\n")
        try:
            res["exit"] = self.proc.wait(timeout=wait_s)
        except subprocess.TimeoutExpired:
            self.proc.terminate()
            res["exit"] = self.proc.wait(timeout=10)
            res["killed"] = True
        except KeyboardInterrupt:
            res["exit"] = self.proc.wait(timeout=wait_s)
        self._fh.close()
        if self.folder and os.path.exists(os.path.join(self.folder, "manifest.json")):
            with open(os.path.join(self.folder, "manifest.json"), encoding="utf-8") as f:
                res["complete"] = bool(json.load(f).get("complete"))
        self.out(f"recording {'closed' if res['complete'] else 'NOT closed cleanly'}: {self.folder}")
        self.proc = None
        return res


# ---------------------------------------------------------------------------------------------- the loop
T1_NOTE = ("Brick shuffle in T1: {n} steps.  Each step is checked and dry run first, then a 5 s countdown; the arm "
           "moves only while the deadman is held.\nAny stop: nothing is retried, runs/brick_shuffle/STOPPED.txt says why.  "
           "Stop between steps: python -m realarm stop (or close this window).\n")


def loop(ctx: Ctx, n: int, kind: str, stack_on: bool = False, press: float = STACK_PRESS) -> int:
    """n steps (skipped targets do not count).  Exit 0 all done, 1 stopped, 2 refused to start, 130 Ctrl+C."""
    out = ctx.out
    why = stopped_block(ctx)
    if why:
        out("REFUSED: " + why)
        return 2
    if n > 1:
        out(T1_NOTE.format(n=n))
    cap = ctx.capture
    if cap is not None:
        cap.start()
    done, skips, code = 0, 0, 0
    st = load_state(ctx.d, kind)
    try:
        while done < n:
            if os.path.exists(ctx.stop_file):
                write_stopped(ctx, f"STOP file ({ctx.stop_file}) before step {done + 1} of {n}", True,
                              load_state(ctx.d, kind))
                out(f"STOP file: stopped between steps after {done} of {n}")
                code = 1
                break
            r = one_step(ctx, kind, stack_on, press)
            st = load_state(ctx.d, kind)
            if r["result"] == "done":
                done, skips = done + 1, 0
                continue
            if r["result"] == "skipped":
                skips += 1
                if skips >= len(TARGETS):
                    write_stopped(ctx, f"every target was refused in a row ({skips}): last: {r['reason'][0]}", True, st)
                    out("!! every target was refused: stopped")
                    code = 1
                    break
                continue
            if r["result"] == "nothing":
                write_stopped(ctx, r["reason"], True, st)
                out("!! " + r["reason"])
                code = 1
                break
            p = write_stopped(ctx, r["reason"], r.get("clean", False), r.get("st") or st, r.get("cup"), r.get("step"))
            out(f"!! {r['reason']}: stopped; nothing more is sent ({p})")
            if not r.get("clean"):
                out("   " + _cup_text(r.get("cup")))
            code = 1
            if r.get("interrupted"):
                raise KeyboardInterrupt
            break
    except KeyboardInterrupt:
        if not os.path.exists(stopped_paths(ctx.d)[0]):
            write_stopped(ctx, "Ctrl+C at the laptop", False, load_state(ctx.d, kind))
        out("Ctrl+C: stopped; nothing more is sent.  " + _cup_text(None))
        code = 130
    finally:
        if cap is not None:
            cap.stop()
    out(f"{done} of {n} step(s) done" + ("" if code == 0 else " (stopped: runs/brick_shuffle/STOPPED.txt)"))
    return code


def _cup_text(cup: Optional[dict]) -> str:
    if cup and cup.get("holding"):
        return "The cup is still HOLDING the brick: scripts\\CUP_OFF.bat switches suction off (drops what it holds)."
    return "If the cup is holding anything, scripts\\CUP_OFF.bat switches suction off (drops what it holds)."


# ---------------------------------------------------------------------------------------------- look
def look(kind: str, images: Optional[Tuple[str, str]] = None, exclude: Optional[dict] = None, snap=None,
         pics: str = PICS, r_ref: float = 39.125, out=print) -> dict:
    """Find the brick with pole cameras A and B (realcam find_bricks; pictures taken by issue21/snap.py with the
    locked colour settings in <pictures>/colour_lock.json).  {"ok", "reason", "x", "y", "angle", "found"}.
    exclude: a brick pose to leave out (the other brick)."""
    import cv2
    from realcam import paths
    from realcam.calib import Sheet2Robot
    from realcam.cameras import cam_models
    from realcam.find import find_bricks
    if images is None:
        shot = f"look_{time.strftime('%Y%m%d_%H%M%S')}"
        rc = (snap or (lambda s: default_snap(s, None if pics == PICS else pics)))(shot)
        if rc == 1:
            return {"ok": False, "reason": "the pole cameras did not both give a picture (snap.py)"}
        images = (os.path.join(pics, f"{shot}_cam_a.jpg"), os.path.join(pics, f"{shot}_cam_b.jpg"))
    frames = {"A": cv2.imread(images[0]), "B": cv2.imread(images[1])}
    if any(v is None for v in frames.values()):
        return {"ok": False, "reason": f"could not read the pictures {images}"}
    models = cam_models(frames)
    if set(models) != {"A", "B"}:
        return {"ok": False, "reason": f"no camera pose for {sorted({'A', 'B'} - set(models))} (realcam locate)"}
    d = paths.load("sheet2robot.json")
    if d is None:
        return {"ok": False, "reason": "no realcam/sheet2robot.json"}
    want = KINDS[kind]["find"]
    res = find_bricks(frames, models, None, Sheet2Robot(d), kinds=sorted({k["find"] for k in KINDS.values()}))
    every = [{k: b[k] for k in ("id", "kind", "x", "y", "yaw", "n_cams", "disagree_mm", "confidence", "flags")}
             for b in res["bricks"]]
    for b in every:
        out(f"   saw {b['id']}: robot ({b['x']:.1f}, {b['y']:.1f}) yaw {b['yaw']:+.1f}, cameras {b['n_cams']}, "
            f"disagree {b['disagree_mm']:.1f} mm, confidence {b['confidence']:.2f}" + "".join(f"; {f}" for f in b["flags"]))
    c = [b for b in res["bricks"] if b["kind"] == want]
    if exclude:
        c = [b for b in c if math.hypot(b["x"] - float(exclude["x"]), b["y"] - float(exclude["y"])) > 40.0]
    base = {"found": every, "images": list(images)}
    if len(c) != 1:
        return {**base, "ok": False, "reason": f"the {kind} ({want}) was found {len(c)} times, not once"}
    b = c[0]
    if b["n_cams"] < 2:
        return {**base, "ok": False, "reason": f"only camera {b['per_cam'][0]['cam']} saw it"}
    if b["disagree_mm"] > LOOK_MAX_DISAGREE:
        return {**base, "ok": False, "reason": f"cameras A and B disagree by {b['disagree_mm']:.1f} mm "
                                               f"(limit {LOOK_MAX_DISAGREE:.0f})"}
    ang = round(wrap_half(b["yaw"] - BRICK_YAW_AT_WRIST0), 1)
    x, y = look_to_flange(b["x"], b["y"], ang, r_ref)
    return {**base, "ok": True, "reason": "found once, cameras agree", "x": x, "y": y, "angle": ang,
            "brick": b["id"], "disagree_mm": b["disagree_mm"], "seen_centre": [b["x"], b["y"]]}


def look_to_flange(x: float, y: float, angle: float, r_ref: float = 39.125) -> Tuple[float, float]:
    """The flange X, Y that puts the cup on a brick the cameras see centred at (x, y), wrist at `angle`."""
    ox, oy = rot(r_ref + angle, CUP_OFFSET)
    return round(x - LOOK_BIAS_MM[0] - ox, 1), round(y - LOOK_BIAS_MM[1] - oy, 1)


# ---------------------------------------------------------------------------------------------- command line
def status(d: str, kind: str, out=print) -> int:
    st = load_state(d, kind)
    if st is None or st.get("x") is None:
        out(f"no pose for the {kind} yet: --at X Y ANGLE or --look")
        return 0
    tgt = next_target(st, False)
    out(f"{kind} at X {st['x']} Y {st['y']} angle {st['angle']:+.1f}, level {st.get('level', 0)} (top "
        f"{top_now(st):.1f} mm); shots {st['n']}; next target #{tgt['k']} {TARGETS[tgt['k']]}; arm parked at "
        f"{park_pose(st)[2]:.0f} mm")
    if st.get("other"):
        o = st["other"]
        out(f"other brick: {o['kind']} at X {o['x']} Y {o['y']} angle {o['angle']:+.1f}, top {o['top_mm']} mm")
    p = stopped_paths(d)[0]
    if os.path.exists(p):
        with open(p, encoding="utf-8") as f:
            out("\n" + f.read())
    return 0


def _set_pose(ctx: Ctx, kind: str, x: float, y: float, a: float, how: str, other: bool, top: Optional[float]):
    from realarm.config import touch_limits
    tl = touch_limits(ctx.cfg)
    bx, by = tl["box"]["x"], tl["box"]["y"]
    if not (bx[0] <= x <= bx[1] and by[0] <= y <= by[1]) or abs(a) > float(tl["angle_max"]):
        raise SystemExit(f"({x}, {y}, {a}) is outside TOUCH2's box X {bx}, Y {by} or wrist +-{tl['angle_max']:.0f}")
    st = load_state(ctx.d, kind) or {"kind": kind, "top_mm": KINDS[kind]["height"], "k": 0, "n": 0, "level": 0,
                                     "other": None, "x": None, "y": None, "angle": None}
    if other:
        st["other"] = {"kind": kind, "top_mm": float(top) if top else KINDS[kind]["height"], "x": x, "y": y,
                       "angle": a, "from": how}
        st["level"] = 0
    else:
        st.update(x=x, y=y, angle=a, level=0, **({"top_mm": float(top)} if top else {}))
        st["from"] = how
    save_state(ctx.d, st)
    append_record(ctx.d, {"t": time.strftime("%Y-%m-%d %H:%M:%S"), "kind": kind, "set": "other" if other else "brick",
                          "x": x, "y": y, "angle": a, "how": how})
    if clear_stopped(ctx):
        ctx.out("STOPPED.txt cleared (kept in runs/brick_shuffle/stopped/)")
    ctx.out(f"{'other brick' if other else kind} set: X {x} Y {y} angle {a:+.1f} ({how})")


def main(argv=None, ctx: Optional[Ctx] = None) -> int:
    ap = argparse.ArgumentParser(prog="brick_shuffle.py", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--brick", default="yellow_2x4", choices=sorted(KINDS))
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--steps", type=int, default=None, help="N steps in a row (T1), recorded unless --no-capture")
    g.add_argument("--status", action="store_true")
    g.add_argument("--at", nargs=3, type=float, metavar=("X", "Y", "ANGLE"))
    g.add_argument("--other-at", nargs=3, type=float, metavar=("X", "Y", "ANGLE"))
    g.add_argument("--no-other", action="store_true")
    g.add_argument("--look", action="store_true")
    g.add_argument("--clear-stopped", action="store_true")
    ap.add_argument("--other", action="store_true", help="with --look: set the OTHER brick")
    ap.add_argument("--images", nargs=2, default=None, metavar=("A_JPG", "B_JPG"), help="--look on saved pictures")
    ap.add_argument("--top", type=float, default=None, help="with --at / --other-at / --look: the brick's height, mm")
    ap.add_argument("--stack-on", action="store_true")
    ap.add_argument("--press", type=float, default=STACK_PRESS)
    ap.add_argument("--no-capture", action="store_true")
    ap.add_argument("--no-live-guard", action="store_true")
    a = ap.parse_args(argv)
    if not (0.0 <= a.press <= 6.0):
        ap.error("--press is 0..6 mm (seating is not measured yet: issues #34 / #55)")
    if ctx is None:
        ctx = Ctx()
        ctx.real = lambda p, n: default_real(p, n, not a.no_live_guard)
    kind = a.brick
    if a.status:
        return status(ctx.d, kind, ctx.out)
    if a.clear_stopped:
        ctx.out("STOPPED cleared" if clear_stopped(ctx) else "no STOPPED.txt")
        return 0
    if a.at:
        _set_pose(ctx, kind, *a.at, how=f"set by hand (--at) {time.strftime('%H:%M:%S')}", other=False, top=a.top)
        return 0
    if a.other_at:
        _set_pose(ctx, kind, *a.other_at, how=f"set by hand (--other-at) {time.strftime('%H:%M:%S')}", other=True,
                  top=a.top)
        return 0
    if a.no_other:
        st = load_state(ctx.d, kind)
        if st:
            st["other"], st["level"] = None, 0
            save_state(ctx.d, st)
        ctx.out("other brick removed from the state")
        return 0
    if a.look:
        st = load_state(ctx.d, kind) or {}
        excl = st.get("other") if not a.other else (st if st.get("x") is not None else None)
        r = look(kind, tuple(a.images) if a.images else None, exclude=excl, pics=ctx.pics,
                 r_ref=float(touch(ctx.cfg)["pr21_wpr"][2]), out=ctx.out)
        ctx.out(f"look: {r['reason']}")
        if not r["ok"]:
            ctx.out("REFUSED: the state was NOT changed")
            return 1
        ctx.out(f"look: seen centre {r['seen_centre']} -> flange ({r['x']}, {r['y']}), wrist {r['angle']:+.1f}")
        _set_pose(ctx, kind, r["x"], r["y"], r["angle"], how=f"pole cameras (--look, {r['brick']}, disagree "
                  f"{r['disagree_mm']:.1f} mm, bias {LOOK_BIAS_MM}, cup offset {CUP_OFFSET}) {time.strftime('%H:%M:%S')}",
                  other=a.other, top=a.top)
        return 0
    if a.steps is not None and ctx.capture is None and not a.no_capture:
        ctx.capture = Capture(ctx.d, label="shuffle_t1", robot_host=ctx.cfg["realarm"].get("real_host"), out=ctx.out)
    return loop(ctx, a.steps if a.steps is not None else 1, kind, a.stack_on, a.press)


if __name__ == "__main__":
    sys.exit(main())
