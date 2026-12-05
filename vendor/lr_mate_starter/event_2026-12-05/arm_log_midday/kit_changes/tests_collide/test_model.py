"""Tests for collide/model.py: geometry, analytic collision cases, and a random-fuzz comparison of check_move against a
slow brute-force point-sampled check.  Run:  python -m pytest -q tests_collide/test_model.py  (from the kit folder)."""
from __future__ import annotations

import math
import os
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from collide import model as M  # noqa: E402
from collide.types import SHEET_Z_WORLD, HeightMap, Obstacle, World  # noqa: E402
from lab import kinematics as K  # noqa: E402

PR21 = [-189.485, 473.568, 0.0, 0.0]
YELLOW = {"size": [128.0, 64.0, 38.4]}
KHAKI = {"size": [128.0, 64.0, 76.8]}


def brick(x, y, h0, h1, label, yaw=0.0, kind="brick"):
    return Obstacle(kind, x, y, (128.0, 64.0), h0, h1, yaw_deg=yaw, label=label, source="test")


def static_world(*extra, hm=None):
    return World(M.static_obstacles() + list(extra), heightmap=hm)


def mentions(chk, *words):
    return any(all(w in p for w in words) for p in chk.problems)


# ------------------------------------------------------------------------------------------------ geometry
def test_pr21_joints_and_configuration():
    j = M.joints_for(PR21)
    assert j is not None
    assert np.allclose(j, [111.8, 29.6, -65.6, 0.0, -24.4, -72.7], atol=0.1)


def test_cup_lip_and_held_brick_follow_the_pose():
    for pose in ([-100.0, 400.0, 50.0, 0.0], [-250.0, 550.0, 120.0, 35.0], [0.0, 300.0, 200.0, -60.0]):
        caps = M.capsules_at(pose, held=KHAKI)
        cup = [c for c in caps if c.name == "cup"][0]
        lip = cup.p1
        assert np.allclose(lip, [pose[0], pose[1], SHEET_Z_WORLD + pose[2]], atol=0.01)
        held = [c for c in caps if c.name == "held brick"]
        assert len(held) == 12                                   # 3 across x 4 up for 64 x 76.8
        d = held[0].p1 - held[0].p0
        assert abs(d[2]) < 1e-6 and abs(np.linalg.norm(d) - 128.0) < 1e-6
        yaw = math.degrees(math.atan2(d[1], d[0]))
        assert abs(K.angle_wrap(2 * (yaw - pose[3]))) < 1e-6    # long side along R[15] (mod 180)
        bottom = min(min(c.p0[2], c.p1[2]) - c.r for c in held)
        under = max(c.r for c in held) - 76.8 / 4 / 2
        assert abs(bottom - (SHEET_Z_WORLD + pose[2] - 76.8 - under)) < 1e-6
        # every corner of the real brick is inside some held capsule
        u = d / np.linalg.norm(d)
        v = np.array([-u[1], u[0], 0.0])
        top = SHEET_Z_WORLD + pose[2]
        for su in (-64, 64):
            for sv in (-32, 32):
                for z in (top, top - 76.8):
                    p = np.array([pose[0], pose[1], 0]) + su * u + sv * v
                    p[2] = z
                    dist = min(_point_seg(p, c.p0, c.p1) - c.r for c in held)
                    assert dist <= 1e-6


def test_batched_ik_fk_match_lab_kinematics():
    rng = np.random.default_rng(7)
    poses = np.c_[rng.uniform(-520, 170, 400), rng.uniform(140, 760, 400), rng.uniform(0, 500, 400),
                  rng.uniform(-120, 120, 400)]
    qb, why = M._ik_line(poses)                      # no seed: every pose on its own, like M._ik
    n_ok = 0
    for p, q, w in zip(poses, qb, why):
        ref, _ = M._ik(p)
        assert (ref is None) == (w != ""), (p, w)
        if ref is not None:
            n_ok += 1
            T = K.fk(q, M._TOOL)                     # same pose (J4/J6 may differ by 360 only)
            assert np.allclose(T, K.fk(ref, M._TOOL), atol=1e-6)
            assert np.allclose(K.angle_wrap(q - ref), 0, atol=1e-6)
    assert n_ok > 300
    O, R = M._fk_batch(qb[why == ""][:20])
    for q, o, r in zip(qb[why == ""][:20], O, R):
        F = K.fk_frames(q)
        assert np.allclose(o, [T[:3, 3] for T in F], atol=1e-9)
        assert np.allclose(r, [T[:3, :3] for T in F], atol=1e-9)


def test_held_accepts_float_and_dict():
    j = M.joints_for(PR21)
    n0 = len(M.robot_capsules(j))
    cube = M.robot_capsules(j, held=60.0)
    br = M.robot_capsules(j, held=YELLOW)
    assert len(cube) > n0 and any(c.name == "held cube" for c in cube)
    assert sum(c.name == "held brick" for c in br) == 6
    assert len(M.robot_capsules(j, held=None)) == n0


def test_static_obstacles_from_poses_json():
    obs = M.static_obstacles()
    by = {o.label: o for o in obs}
    a, b = by["pole A"], by["pole B"]
    # poses.json C_sheet_mm through sheet2robot.json (phi 179.938, t 20.663, 291.153)
    assert abs(a.x - 44.7) < 1 and abs(a.y - 726.4) < 1 and abs(a.h1 - 783.0) < 1
    assert abs(b.x + 421.0) < 1 and abs(b.y - 720.1) < 1 and abs(b.h1 - 797.6) < 1
    assert by["camera A"].kind == "camera" and by["robot base"].kind == "base"
    assert "trolley plate" in by and "handle" not in by and "compressor" not in by
    cfg = M.load_cfg()
    cfg["handle"]["enabled"] = True
    assert any(o.kind == "handle" for o in M.static_obstacles(cfg=cfg))


# ------------------------------------------------------------------------------------------------ analytic cases
def test_clear_move_is_ok():
    chk = M.check_move([-300, 350, 150, 0], [-50, 550, 150, 30], static_world())
    assert chk.ok, chk.problems
    assert 15 <= chk.min_clearance_mm < 999


def test_pole_in_the_way():
    w = static_world()
    chk = M.check_move([-150, 700, 100, 0], [140, 700, 100, 0], w)     # passes 26 mm from pole A's axis
    assert not chk.ok and mentions(chk, "pole A")
    assert any(h.obstacle == "pole A" and h.clearance_mm < 0 for h in chk.hits)
    assert M.check_move([-150, 550, 100, 0], [140, 550, 100, 0], w).ok


def test_brick_tower_beside_the_path():
    tower = brick(-200, 450, 0, 230.4, "tower")
    w = static_world(tower)
    near = M.check_move([-200, 300, 100, 0], [-200, 600, 100, 0], w)  # straight through it
    assert not near.ok and mentions(near, "tower")
    beside = M.check_move([-80, 300, 100, 90], [-80, 600, 100, 90], w)  # 56 mm from its face: too close
    assert not beside.ok and mentions(beside, "tower")
    far = M.check_move([20, 300, 100, 90], [20, 550, 100, 90], w)
    assert far.ok, far.problems
    above = M.check_move([-200, 300, 300, 0], [-200, 600, 300, 0], w)  # cup 70 mm over its top
    assert above.ok, above.problems


def test_place_onto_tower_top_needs_ignore():
    tower = brick(-200, 450, 0, 230.4, "tower")
    w = static_world(tower)
    top = 230.4 + 38.4
    hover = [-200, 450, top + 60, 0]
    seat = [-200, 450, top, 0]
    no_ign = M.check_move(hover, seat, w, held=YELLOW)
    assert not no_ign.ok and mentions(no_ign, "held brick", "tower")
    ok = M.check_move(hover, seat, w, held=YELLOW, ignore=("tower",), contact="place")
    assert ok.ok, ok.problems
    pressed = M.check_move(hover, [-200, 450, top - 5, 0], w, held=YELLOW, ignore=("tower",), contact="place")
    assert pressed.ok, pressed.problems
    too_deep = M.check_move(hover, [-200, 450, top - 25, 0], w, held=YELLOW, ignore=("tower",), contact="place")
    assert not too_deep.ok and mentions(too_deep, "push")
    # ignore alone (no contact): the held brick may come right down to the top (12 mm: model overshoot + growth)
    touch = M.check_move(hover, [-200, 450, top + 12, 0], w, held=YELLOW, ignore=("tower",))
    assert touch.ok, touch.problems
    # a place onto the bare sheet: the held brick may sit on it
    sheet = M.check_move([-30, 330, 120, 0], [-30, 330, 38.4, 0], w, held=YELLOW, contact="place")
    assert sheet.ok, sheet.problems
    into_sheet = M.check_move([-30, 330, 120, 0], [-30, 330, 10, 0], w, held=YELLOW, contact="place")
    assert not into_sheet.ok and mentions(into_sheet, "table")


def test_pick_press_cup_only():
    b = brick(-100, 400, 0, 38.4, "b1")
    w = static_world(b)
    hover, grip = [-100, 400, 120, 0], [-100, 400, 38.4 - 15, 0]
    assert not M.check_move(hover, grip, w).ok
    assert not M.check_move(hover, grip, w, ignore=("b1",)).ok            # pressing needs contact="pick"
    chk = M.check_move(hover, grip, w, ignore=("b1",), contact="pick")
    assert chk.ok, chk.problems
    assert M.check_move(grip, hover, w, ignore=("b1",), contact="pick").ok   # and back up
    deep = M.check_move(hover, [-100, 400, 38.4 - 30, 0], w, ignore=("b1",), contact="pick")
    assert not deep.ok and mentions(deep, "suction cup", "b1")
    sideways = M.check_move([-160, 400, 25, 0], [-100, 400, 23.4, 0], w, ignore=("b1",), contact="pick")
    assert not sideways.ok and any("straight up/down" in t for t in sideways.warnings)


def test_tool_bar_clips_tall_tower_when_wrist_angle_is_wrong():
    # bar along R[15] = 0 (bar_yaw_world_deg 0): 75 mm half-length + 14 mm; the tower's face is 76 mm from the cup
    tower = brick(-250, 450, 0, 230.4, "tower")
    b = brick(-110, 450, 0, 38.4, "b1", yaw=90.0)
    w = static_world(tower, b)
    wrong = M.check_move([-110, 450, 120, 0], [-110, 450, 23.4, 0], w, ignore=("b1",), contact="pick")
    assert not wrong.ok and mentions(wrong, "tool bar", "tower")
    right = M.check_move([-110, 450, 120, 90], [-110, 450, 23.4, 90], w, ignore=("b1",), contact="pick")
    assert right.ok, right.problems


def test_held_long_brick_clips_tower_when_wrist_angle_is_wrong():
    tower = brick(-250, 450, 0, 153.6, "tower")       # two khaki bricks: the tool bar passes over it
    w = static_world(tower)
    wrong = M.check_move([-110, 450, 140, 0], [-110, 450, 38.4, 0], w, held=YELLOW, contact="place")
    assert not wrong.ok and mentions(wrong, "held brick", "tower")
    assert not any("tool bar" in p for p in wrong.problems)
    right = M.check_move([-110, 450, 140, 90], [-110, 450, 38.4, 90], w, held=YELLOW, contact="place")
    assert right.ok, right.problems


def test_self_collision_near_the_base():
    w = static_world()
    chk = M.check_pose([0, 160, 50, 0], w)
    assert not chk.ok and mentions(chk, "robot's own")
    mv = M.check_move([-100, 400, 50, 0], [0, 160, 50, 0], w)
    assert not mv.ok and mentions(mv, "robot's own")
    assert any(h.obstacle.startswith("the robot's own") and h.clearance_mm < 0 for h in mv.hits)


def test_unreachable_is_a_problem_not_a_crash():
    w = static_world()
    assert M.joints_for([-510, 745, 0, 0]) is None
    assert M.capsules_at([-510, 745, 0, 0]) is None
    p = M.check_pose([-510, 745, 0, 0], w)
    assert not p.ok and mentions(p, "cannot")
    mv = M.check_move([-189, 473, 100, 0], [-505, 740, 0, 0], w)
    assert not mv.ok and mentions(mv, "cannot")
    far = M.check_move([0, 400, 100, 0], [900, 900, 100, 0], w)     # outside TOUCH2's box and the reach
    assert not far.ok and mentions(far, "TOUCH2's box") and mentions(far, "cannot")
    assert M.clearance_profile([-510, 745, 0, 0], [-510, 745, 0, 0], w) == []


def test_joint_limit_and_wrist_rules():
    w = static_world()
    lim = M.check_pose([-390, 600, 500, 0], w)       # J5 about -115 (limit -120)
    assert not lim.ok and mentions(lim, "J5", "limit")
    cfg = M.load_cfg()
    cfg["j5_min_deg"] = 40.0                         # J5 is about -31 here: the rule must fire
    p = M.check_pose(PR21[:2] + [50.0, 0.0], w, cfg=cfg)
    assert not p.ok and mentions(p, "nearly straight")


def test_heightmap_and_unseen_policy():
    ny, nx = 40, 40
    H = np.zeros((ny, nx))
    H[18:22, 18:22] = 200.0                           # a 40 mm column at (-200 + 200, ...)
    seen = np.ones((ny, nx), bool)
    hm = HeightMap(x0=-400.0, y0=250.0, cell=10.0, h=H, seen=seen)
    w = static_world(hm=hm)
    cx, cy = -400 + 19.5 * 10, 250 + 19.5 * 10
    assert not M.check_move([cx, cy - 150, 100, 0], [cx, cy + 150, 100, 0], w).ok
    assert M.check_move([cx, cy - 150, 280, 0], [cx, cy + 150, 280, 0], w).ok
    seen2 = seen.copy()
    seen2[:, :] = True
    seen2[5:10, 5:10] = False
    hm2 = HeightMap(x0=-400.0, y0=250.0, cell=10.0, h=np.zeros((ny, nx)), seen=seen2)
    w2 = static_world(hm=hm2)
    ux, uy = -400 + 70, 250 + 70
    low = M.check_move([ux - 100, uy, 50, 0], [ux + 100, uy, 50, 0], w2)
    assert not low.ok and mentions(low, "no camera could see")
    high = M.check_move([ux - 100, uy, 200, 0], [ux + 100, uy, 200, 0], w2)
    assert high.ok, high.problems
    cfg = M.load_cfg()
    cfg["unseen_policy"] = "warn"
    warn = M.check_move([ux - 100, uy, 50, 0], [ux + 100, uy, 50, 0], w2, cfg=cfg)
    assert warn.ok and any("no camera could see" in t for t in warn.warnings)


def test_profile_and_as_dict():
    prof = M.clearance_profile([-300, 350, 150, 0], [-50, 550, 150, 30], static_world())
    assert len(prof) >= 30 and all(set(("s", "min_clearance_mm", "joints")) <= set(r) for r in prof)
    d = M.check_move([-150, 700, 100, 0], [140, 700, 100, 0], static_world()).as_dict()
    assert d["ok"] is False and d["hits"]


# ------------------------------------------------------------------------------------------------ speed
def busy_world(rng=None):
    rng = rng or np.random.default_rng(1)
    obs = []
    for i in range(10):
        obs.append(brick(rng.uniform(-450, 50), rng.uniform(250, 650), 0, rng.choice([38.4, 76.8, 153.6]),
                         f"b{i}", yaw=rng.uniform(0, 180)))
    H = np.zeros((60, 70))
    H[10:25, 30:36] = 76.8
    H[40:50, 5:15] = 38.4 + rng.uniform(0, 3, (10, 10))
    seen = np.ones(H.shape, bool)
    seen[30:36, 50:60] = False
    hm = HeightMap(x0=-470.0, y0=170.0, cell=10.0, h=H, seen=seen)
    return static_world(*obs, hm=hm)


def test_speed_600mm_move():
    w = busy_world()
    a, b = [-420, 280, 300, -40], [100, 580, 300, 40]          # 600 mm long, held khaki brick
    assert abs(np.linalg.norm(np.subtract(a[:3], b[:3])) - 600) < 1
    M.check_move(a, b, w, held=KHAKI)                          # warm the caches
    ts = []
    for _ in range(7):
        t = time.perf_counter()
        chk = M.check_move(a, b, w, held=KHAKI)
        ts.append((time.perf_counter() - t) * 1000)
    ms = sorted(ts)[len(ts) // 2]
    print(f"\ncheck_move 600 mm, held brick, busy world: median {ms:.1f} ms (min {min(ts):.1f}, max {max(ts):.1f}); "
          f"ok={chk.ok}")
    assert ms < 50.0


# ------------------------------------------------------------------------------------------------ brute-force fuzz
def _point_seg(p, a, b):
    ab = b - a
    t = 0.0 if ab @ ab < 1e-12 else min(1.0, max(0.0, float((p - a) @ ab / (ab @ ab))))
    return float(np.linalg.norm(p - (a + t * ab)))


def _pts_on(a, b, step):
    n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
    return a[None, :] + np.linspace(0, 1, n + 1)[:, None] * (b - a)[None, :]


def _dist_points_prism(P, o: Obstacle):
    """Signed distance of points P (N,3 WORLD) to a vertical prism, written independently of model._prism_sdf."""
    z0, z1 = SHEET_Z_WORLD + o.h0, SHEET_Z_WORLD + o.h1
    dx, dy = P[:, 0] - o.x, P[:, 1] - o.y
    if o.shape == "cyl":
        rr = o.size[0] / 2.0
        rho = np.hypot(dx, dy)
        out_r = np.maximum(rho - rr, 0.0)
        out_z = np.maximum(np.maximum(z0 - P[:, 2], P[:, 2] - z1), 0.0)
        outside = np.hypot(out_r, out_z)
        inside = -np.minimum(rr - rho, np.minimum(P[:, 2] - z0, z1 - P[:, 2]))
    else:
        c, s = math.cos(math.radians(o.yaw_deg)), math.sin(math.radians(o.yaw_deg))
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        hx, hy = o.size[0] / 2.0, o.size[1] / 2.0
        cx, cy = np.clip(lx, -hx, hx), np.clip(ly, -hy, hy)
        cz = np.clip(P[:, 2], z0, z1)
        outside = np.sqrt((lx - cx) ** 2 + (ly - cy) ** 2 + (P[:, 2] - cz) ** 2)
        inside = -np.minimum(np.minimum(hx - np.abs(lx), hy - np.abs(ly)), np.minimum(P[:, 2] - z0, z1 - P[:, 2]))
    is_in = outside <= 0.0
    return np.where(is_in, inside, outside)


def _surface_under(x0, x1, y0, y1, cfg):
    s = cfg["floor_h"]
    for key in ("plate_rect", "sheet_rect"):
        r = cfg[key]
        if x1 >= r["x"][0] and x0 <= r["x"][1] and y1 >= r["y"][0] and y0 <= r["y"][1]:
            s = max(s, r["h"])
    return s


def brute_min_clearance(p_from, p_to, obstacles, held, cfg, path_step=2.0, pt_step=2.0):
    """Slow reference: IK every path_step mm, points every pt_step mm on every capsule axis, independent distances.
    Returns the min clearance over obstacles (not ignored), the table (all but the cup / held) and the self pairs."""
    a0, a1 = np.array(p_from, float), np.array(p_to, float)
    n = max(1, int(math.ceil(max(np.linalg.norm(a1[:3] - a0[:3]),
                                 abs(a1[3] - a0[3]) * math.pi / 180 * 120) / path_step)))
    best = math.inf
    seed = None
    for s in np.linspace(0, 1, n + 1):
        p = a0 + s * (a1 - a0)
        j = M.joints_for(p, seed)
        if j is None:
            return None
        seed = j
        caps = M.robot_capsules(j, held)
        pts = [_pts_on(c.p0, c.p1, pt_step) for c in caps]
        for c, P in zip(caps, pts):
            if c.name == "base column":
                continue
            for o in obstacles:
                best = min(best, float(np.min(_dist_points_prism(P, o))) - c.r)
            if c.name != "cup" and not c.name.startswith("held"):
                for q in P:
                    sfc = _surface_under(q[0] - c.r, q[0] + c.r, q[1] - c.r, q[1] + c.r, cfg)
                    best = min(best, q[2] - c.r - SHEET_Z_WORLD - sfc)
        byname = {}
        for c, P in zip(caps, pts):
            byname.setdefault("held" if c.name.startswith("held") else c.name, []).append((c, P))
        for a, b in M.SELF_PAIRS:
            for ca, Pa in byname.get(a, []):
                for cb, Pb in byname.get(b, []):
                    d = np.min(np.linalg.norm(Pa[:, None, :] - Pb[None, :, :], axis=-1))
                    best = min(best, float(d) - ca.r - cb.r)
    return best


def _random_case(rng):
    obs = []
    for i in range(int(rng.integers(2, 6))):
        if rng.random() < 0.25:
            d = rng.uniform(30, 120)
            obs.append(Obstacle("pole", rng.uniform(-450, 100), rng.uniform(200, 700), (d, d), -5.0,
                                rng.uniform(100, 600), shape="cyl", label=f"c{i}", source="fuzz"))
        else:
            h1 = float(rng.choice([38.4, 76.8, 115.2, 153.6, 230.4]))
            obs.append(Obstacle("brick", rng.uniform(-450, 100), rng.uniform(200, 700),
                                (rng.uniform(40, 140), rng.uniform(40, 140)), 0.0, h1,
                                yaw_deg=rng.uniform(-90, 90), label=f"b{i}", source="fuzz"))
    while True:
        a = [rng.uniform(-450, 120), rng.uniform(180, 700), rng.uniform(20, 400), rng.uniform(-60, 60)]
        d = rng.normal(size=3)
        d *= rng.uniform(40, 250) / np.linalg.norm(d)
        b = [a[0] + d[0], a[1] + d[1], float(np.clip(a[2] + d[2], 0, 500)), a[3] + rng.uniform(-30, 30)]
        if M.joints_for(a) is not None and M.joints_for(b) is not None:
            break
    held = [None, YELLOW, KHAKI, 60.0][int(rng.integers(0, 4))]
    return obs, a, b, held


@pytest.mark.parametrize("seed", range(24))
def test_fuzz_against_brute_force(seed):
    rng = np.random.default_rng(1000 + seed)
    obs, a, b, held = _random_case(rng)
    cfg = M.load_cfg()
    world = World(list(obs))
    clr = 15.0
    prof = M.clearance_profile(a, b, world, held=held, clearance_mm=clr, cfg=cfg)
    chk = M.check_move(a, b, world, held=held, clearance_mm=clr, cfg=cfg)
    ref = brute_min_clearance(a, b, obs, held, cfg)
    if ref is None or len(prof) == 0:
        assert not chk.ok
        return
    cap = clr + cfg["margin_report_mm"]
    fast = min(chk.min_clearance_mm, cap)
    ref_c = min(ref, cap)
    growth = max(r["growth_mm"] for r in prof)
    # conservative: never reports more room than there is (1 mm for the reference's point spacing)
    assert fast <= ref_c + 1.0, (fast, ref_c)
    # and not too pessimistic: at most the between-sample growth (+ table edge 5 mm + spacing)
    assert fast >= ref_c - growth - 6.5, (fast, ref_c, growth)
    if ref < 0:
        assert not chk.ok
    clearance_problems = [p for p in chk.problems if "would hit" in p or "would pass only" in p]
    if ref >= max(clr, cfg["self_clearance_mm"]) + growth + 6.5:
        assert not clearance_problems, (ref, chk.problems)


def test_fuzz_suite_has_both_verdicts():
    """The fuzz cases above must include both collisions and clear moves (else they prove little)."""
    oks = []
    for seed in range(24):
        rng = np.random.default_rng(1000 + seed)
        obs, a, b, held = _random_case(rng)
        oks.append(M.check_move(a, b, World(list(obs)), held=held).ok)
    assert 3 <= sum(oks) <= 21, oks
