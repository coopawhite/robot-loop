"""python -m collide <command>      (the camera collision guard; docs/COLLISION.md)

  check PLAN.json [PLAN.json ...] [--start x,y,h,angle | --start none] [--newest] [--json]
        every move of the plan(s) against the STATIC model (camera poles, robot base, trolley handrail, the arm
        itself, the held brick, wrist turns low down): no cameras, no robot.  Prints the verdict per move and the
        closest approach to each thing.  --newest: the newest plan in runs/realarm/ and in runs/brick_shuffle/.
        Default start: collide/config.json check_start (the park spot, 300 mm up).  Exit 0 = all fine, 2 = refused.
  look  [--images A=a.jpg,B=b.jpg] [--pose x,y,h,angle | --host auto|IP] [--out DIR]
        take pictures with pole cameras A and B, build the World, save an overlay per camera and a top view.
        --host reads where the arm is (read only) so the arm is masked out; without it the arm counts as an obstacle.
  watch [--seconds 30] [--pose ... | --host ...]
        run the live watch on the open cameras for N seconds and print what it sees (nothing moves the robot).
  selftest
        the model, the scene and the live watch on bundled synthetic data (collide/selftest/).  Exit 0 = pass.

Nothing here commands the robot or writes a register.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
KIT = os.path.dirname(HERE)
if KIT not in sys.path:
    sys.path.insert(0, KIT)


def _floats(s: str, n: int):
    v = [float(x) for x in s.replace(" ", "").split(",")]
    if len(v) != n:
        raise SystemExit(f"expected {n} numbers separated by commas, got {s!r}")
    return v


def _live_pose(host: str):
    """Where the arm is, as a cup pose [x, y, h, angle] (read only: /KCL/show curpos)."""
    from lab.robots import WebRegisterRobot
    from realarm import config as C
    from realarm.touch import TouchLink
    cfg = C.load()
    if host == "auto":
        host = cfg["realarm"]["real_host"]
    h, _, p = host.partition(":")
    link = TouchLink(WebRegisterRobot(h, int(p or 80), timeout=2.0), cfg, real=True)
    tl = C.touch_limits(cfg)
    pose = link.pose()
    return [pose[0], pose[1], pose[2] - tl["pr21_z"], ((pose[5] - tl["pr21_wpr"][2]) + 180.0) % 360.0 - 180.0]


def _arm_pose(a):
    if getattr(a, "pose", None):
        return _floats(a.pose, 4)
    if getattr(a, "host", None):
        try:
            p = _live_pose(a.host)
            print(f"arm (read from the controller): X {p[0]:.0f} Y {p[1]:.0f}, {p[2]:.0f} mm above the sheet, "
                  f"wrist {p[3]:.0f} deg")
            return p
        except Exception as e:                      # noqa: BLE001
            print(f"could not read the arm's position ({type(e).__name__}: {e}): the arm is NOT masked out")
    else:
        print("no --pose / --host: the arm is NOT masked out (if it is in view it counts as an obstacle)")
    return None


# ------------------------------------------------------------------ check
def _newest_plans():
    out = []
    rr = sorted(glob.glob(os.path.join(KIT, "runs", "realarm", "*", "plan.json")), key=os.path.getmtime)
    if rr:
        out.append(rr[-1])
    bs = [p for p in glob.glob(os.path.join(KIT, "runs", "brick_shuffle", "*.json"))
          if os.path.basename(p) not in ("state.json",)]
    bs = [p for p in bs if _is_plan(p)]
    if bs:
        out.append(sorted(bs, key=os.path.getmtime)[-1])
    return out


def _is_plan(p):
    try:
        with open(p, encoding="utf-8") as f:
            return isinstance(json.load(f).get("steps"), list)
    except (OSError, ValueError, AttributeError):
        return False


def cmd_check(a) -> int:
    from collide.guard import check_plan, load_cfg, settings_block
    from realarm import config as C
    cfg = C.load()
    gc = load_cfg(settings_block(cfg))
    plans = list(a.plans or [])
    if a.newest:
        nw = _newest_plans()
        if not nw:
            print("no plans found in runs/realarm/*/plan.json or runs/brick_shuffle/*.json")
        plans += nw
    if not plans:
        print("nothing to check: give PLAN.json or --newest")
        return 1
    start = None if a.start == "none" else (_floats(a.start, 4) if a.start else list(gc["check_start"]))
    worst = 0
    out_all = []
    for pf in plans:
        t0 = time.perf_counter()
        r = check_plan(pf, start=start, cfg=cfg, closest=True)
        ms = (time.perf_counter() - t0) * 1000.0
        out_all.append({"plan": pf, **r})
        if a.json:
            continue
        print(f"\n=== {pf}")
        print(f"    start {'(not checked: unknown)' if start is None else [round(v, 1) for v in start]} "
              f"[x, y, mm above the sheet, wrist];  tool bar camera end: "
              f"{'NOT MEASURED (0 and 180 both checked)' if r['bar_yaw_world_deg'] is None else r['bar_yaw_world_deg']};"
              f"  rails: {', '.join(r['rails']) or 'none'};  {ms:.0f} ms")
        for p in r["validation_problems"][:3]:
            if "collision model" not in p:
                print(f"    (realarm validation also says: {p})")
        summary = {}
        for m in r["moves"]:
            near = list(m.get("closest", {}).items())[:2]
            near_t = ", ".join(f"{k} {v['clearance_mm']:.0f} mm ({v['part']})" for k, v in near) or "-"
            print(f"  {'OK ' if m['ok'] else 'NO!'} #{m['i'] + 1:<3} {m['label'][:46]:46s} min {m['min_clearance_mm']:6.0f} mm"
                  f"  nearest: {near_t}")
            for p in m["problems"]:
                print(f"         REFUSED: {p}")
            for k, v in m.get("closest", {}).items():
                if k not in summary or v["clearance_mm"] < summary[k][0]:
                    summary[k] = (v["clearance_mm"], m["i"] + 1, v["part"], v["at"])
        print("  closest approach over the whole plan:")
        for k, (c, i, part, at) in sorted(summary.items(), key=lambda kv: kv[1][0]):
            print(f"    {k:34s} {c:7.1f} mm  (#{i}, {part}, at X{at[0]:.0f} Y{at[1]:.0f} h{at[2]:.0f})")
        print(f"  VERDICT: {'all moves fine' if r['ok'] else str(len(r['refusals'])) + ' refusal(s): do not run it'}")
        worst = max(worst, 0 if r["ok"] else 2)
    if a.json:
        print(json.dumps(out_all, indent=1, default=str))
        worst = 0 if all(x["ok"] for x in out_all) else 2
    return worst


# ------------------------------------------------------------------ look
def cmd_look(a) -> int:
    import cv2
    from collide import model as M
    from collide.guard import load_cfg, settings_block, static_obstacles
    from collide.scene import build_world, draw_topdown, draw_world
    from realarm import config as C
    from realcam import paths as rpaths
    from realcam.calib import Sheet2Robot
    from realcam.cameras import cam_models, frames_for
    gc = load_cfg(settings_block(C.load()))
    pose = _arm_pose(a)
    t0 = time.perf_counter()
    frames = frames_for(("A", "B"), a.images)
    t_pic = time.perf_counter() - t0
    miss = [r for r in ("A", "B") if frames.get(r) is None]
    if miss:
        print(f"no picture from camera {', '.join(miss)}")
        return 1
    models = cam_models(frames)
    s2r = Sheet2Robot(rpaths.load("sheet2robot.json"))
    caps = M.capsules_at(pose, None) if pose else None
    t1 = time.perf_counter()
    world = build_world(frames, models, s2r, robot_caps=caps, static=static_obstacles(gc))
    t_w = time.perf_counter() - t1
    out = a.out or os.path.join(KIT, "runs", "collide", f"look_{time.strftime('%Y%m%d_%H%M%S')}")
    os.makedirs(out, exist_ok=True)
    for r in ("A", "B"):
        cv2.imwrite(os.path.join(out, f"{r}_world.jpg"), draw_world(frames[r], models[r], s2r, world))
        cv2.imwrite(os.path.join(out, f"{r}_raw.jpg"), frames[r])
    cv2.imwrite(os.path.join(out, "top.jpg"), draw_topdown(world, frames["A"], models["A"], s2r))
    hm = world.heightmap
    info = {"pictures_s": round(t_pic, 2), "world_s": round(t_w, 2), "pose": pose,
            "camera_pose": {r: models[r].get("pose_src") for r in models},
            "obstacles": [{"kind": o.kind, "label": o.label, "x": round(o.x, 1), "y": round(o.y, 1),
                           "size": [round(v, 1) for v in o.size], "h0": round(o.h0, 1), "h1": round(o.h1, 1),
                           "source": o.source} for o in world.obstacles],
            "unseen_cells": int((~hm.seen).sum()), "cells": int(hm.seen.size), "notes": world.notes}
    with open(os.path.join(out, "world.json"), "w") as f:
        json.dump(info, f, indent=1)
    print(f"pictures {t_pic:.2f} s, World {t_w:.2f} s; cameras: {info['camera_pose']}")
    for o in info["obstacles"]:
        print(f"  {o['kind']:8s} {o['label'][:40]:40s} X{o['x']:6.0f} Y{o['y']:6.0f}  h {o['h0']:.0f}..{o['h1']:.0f}"
              f"  ({o['source']})")
    for n in world.notes:
        print(f"  note: {n}")
    print(f"saved: {out}  (A_world.jpg, B_world.jpg, top.jpg, world.json): check them by eye")
    return 0


# ------------------------------------------------------------------ watch
def cmd_watch(a) -> int:
    from collide import model as M
    from collide.guard import load_cfg, settings_block, static_obstacles
    from collide.monitor import LiveWatch
    from collide.types import World
    from realarm import config as C
    from realcam import paths as rpaths
    from realcam.calib import Sheet2Robot
    from realcam.cameras import FreshCams, cam_models, cams_cfg, open_role
    gc = load_cfg(settings_block(C.load()))
    pose = _arm_pose(a)
    cc = cams_cfg()
    caps = {}
    for r in ("A", "B", "wrist"):
        if r in cc:
            try:
                caps[r] = open_role(r, cc)[0]
            except (Exception, SystemExit) as e:    # noqa: BLE001
                print(f"camera {r} did not open: {e}")
    if not caps:
        return 1
    cams = FreshCams(caps)
    s2r = Sheet2Robot(rpaths.load("sheet2robot.json"))
    lw = LiveWatch(cams, cam_models, s2r)
    held_caps = M.capsules_at(pose, None) if pose else []
    p = pose or [0.0, 0.0, 300.0, 0.0]
    try:
        lw.arm(p, p, lambda s: held_caps or [], World(obstacles=static_obstacles(gc)))
        lw.start()
        print(f"watching {', '.join(sorted(caps))} for {a.seconds:.0f} s (Ctrl+C ends it)...")
        seen, t0, stops = 0, time.monotonic(), 0
        try:
            while time.monotonic() - t0 < a.seconds:
                time.sleep(0.1)
                ev = lw.all_events()
                for e in ev[seen:]:
                    stops += e.severity == "stop"
                    print(f"  {time.monotonic() - t0:6.1f} s  {e.severity.upper():4s} {e.kind:14s} camera {e.cam}: {e.text}")
                seen = len(ev)
        except KeyboardInterrupt:
            pass
        lw.stop()
        print("latency:", json.dumps(lw.latency()))
        print(f"{seen} event(s), {stops} that would stop a run")
        return 2 if stops else 0
    finally:
        lw.stop()
        cams.close()


# ------------------------------------------------------------------ selftest
def cmd_selftest(a) -> int:
    import cv2
    import numpy as np
    from collide import guard as GD
    from collide.monitor import LiveWatch
    from collide.scene import build_world
    from collide.types import World
    from realarm import config as C
    from realcam.calib import Sheet2Robot
    cfg = C.load()
    gc = GD.load_cfg(GD.settings_block(cfg))
    res = []

    def ok(name, cond, detail=""):
        res.append(bool(cond))
        print(f"  {'PASS' if cond else 'FAIL'}  {name}{(': ' + detail) if detail else ''}")

    print("collide selftest (synthetic data in collide/selftest/; no cameras, no robot)")
    g = GD.Guard(cfg, gc)
    static = World(obstacles=list(g.static))
    t = time.perf_counter()
    m = g.check([100.0, 650.0, 250.0, 0.0], [-60.0, 740.0, 250.0, 0.0], static)
    ms = (time.perf_counter() - t) * 1000.0
    ok("a move through pole A is refused", not m.ok and any("pole A" in p for p in m.problems), f"{ms:.0f} ms")
    m = g.check([120.0, 440.0, 300.0, 0.0], [-189.0, 474.0, 300.0, 0.0], static)
    ok("a clear move at 300 mm passes", m.ok, f"min clearance {m.min_clearance_mm:.0f} mm")
    yb = {"size": [128.0, 64.0, 38.4]}
    m = g.check([-200.0, 350.0, 87.3, 75.0], [-190.0, 540.0, 78.3, -80.0], static, held=yb)
    ok("13:17 near miss: the 155 deg wrist turn at 78 mm is refused", not m.ok, (m.problems or [""])[0][:80])
    m = g.check([-190.0, 540.0, 88.3, -80.0], [-190.0, 540.0, 300.0, -80.0], static)
    ok("13:17 near miss: the straight rise into the handrail is refused",
       not m.ok and any("handrail" in p for p in m.problems), (m.problems or [""])[0][:80])
    T = json.load(open(os.path.join(HERE, "selftest", "truth.json")))
    frames = {r: cv2.imread(os.path.join(HERE, "selftest", f"{r}.jpg")) for r in ("A", "B")}
    models = {r: {k: np.asarray(v, float) for k, v in mm.items()} for r, mm in T["models"].items()}
    s2r = Sheet2Robot(T["sheet2robot"])
    t = time.perf_counter()
    world = build_world(frames, models, s2r, static=g.static)
    tw = time.perf_counter() - t
    top = world.heightmap.max_in_disc(T["x"], T["y"], 40.0)
    ok("the scene finds the synthetic tower", abs(top - T["top_h"]) <= 25.0,
       f"measured {top:.0f} mm, true {T['top_h']:.0f} mm, World {tw:.2f} s")
    world = g._assemble(world)
    m = g.check([-330.0, 380.0, 100.0, 0.0], [-60.0, 500.0, 100.0, 0.0], world, held=yb)
    ok("a held brick through the tower is refused", not m.ok and any("tower" in p or "height map" in p
                                                                       for p in m.problems), (m.problems or [""])[0][:90])
    m = g.check([-330.0, 380.0, 330.0, 0.0], [-60.0, 500.0, 330.0, 0.0], world, held=yb)
    ok("the same move 330 mm up passes", m.ok, f"min clearance {m.min_clearance_mm:.0f} mm")

    class _Cams:
        def __init__(self):
            self.k, self.extra = 0, None

        def fresh_frames(self, after=None, timeout=1.5):
            self.k += 1
            out = {}
            for r, f in frames.items():
                f = f.copy()
                if self.extra and r == "A":
                    cv2.rectangle(f, self.extra[0], self.extra[1], (40, 60, 160), -1)
                out[r] = f
            return out, {r: {"fresh": True, "after_s": 0.033 * self.k} for r in out}
    cams = _Cams()
    lw = LiveWatch(cams, lambda fr: {r: models[r] for r in fr}, s2r)
    lw.arm([-189.0, 474.0, 300.0, 0.0], [-189.0, 474.0, 300.0, 0.0], lambda s: [], World())
    for _ in range(3):
        lw.poll()
        time.sleep(0.03)
    quiet = lw.tripped() is None
    from realcam.geometry import project
    sx, sy = s2r.to_sheet(-60.0, 380.0)
    uv = project([[float(sx), float(sy), 0.0]], models["A"]["K"], models["A"]["dist"], models["A"]["R"],
                 models["A"]["t"])[0]
    u, v = int(uv[0]), int(uv[1])
    cams.extra = ((u - 90, v - 90), (u + 90, v + 90))
    for _ in range(4):
        lw.poll()
        time.sleep(0.03)
    ev = lw.tripped()
    ok("live watch: quiet on unchanged pictures, stops on a new thing on the sheet", quiet and ev is not None,
       f"{ev.kind}: {ev.text[:60]}" if ev else "no event")
    n_ok = sum(res)
    print(f"{n_ok}/{len(res)} passed")
    return 0 if n_ok == len(res) else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m collide", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("check")
    p.add_argument("plans", nargs="*")
    p.add_argument("--start", default=None, help="x,y,h,angle where the arm starts (default: config check_start); "
                                                 "'none' = do not check the first move's path")
    p.add_argument("--newest", action="store_true", help="the newest plan in runs/realarm/ and runs/brick_shuffle/")
    p.add_argument("--json", action="store_true")
    for name in ("look", "watch"):
        p = sub.add_parser(name)
        p.add_argument("--pose", default=None, help="x,y,h,angle of the cup (to mask the arm out)")
        p.add_argument("--host", default=None, help="read the arm's position from the controller (read only); "
                                                    "auto = realarm/settings.json real_host")
        if name == "look":
            p.add_argument("--images", default=None, help="A=path,B=path instead of the cameras")
            p.add_argument("--out", default=None)
        else:
            p.add_argument("--seconds", type=float, default=30.0)
    sub.add_parser("selftest")
    a = ap.parse_args(argv)
    return {"check": cmd_check, "look": cmd_look, "watch": cmd_watch, "selftest": cmd_selftest}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
