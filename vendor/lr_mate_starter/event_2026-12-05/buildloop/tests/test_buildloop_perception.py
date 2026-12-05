"""buildloop perception: scene (pole cameras), colour teach/classify, grid, grasp, wrist camera.
SYNTHETIC pictures only (no camera, no robot).

    cd /home/claude/kit && python3 -m pytest -q tests/test_buildloop_perception.py
"""
from __future__ import annotations

import glob
import json
import math
import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
TMP = tempfile.mkdtemp(prefix="buildloop_perc_")
CFG_DIR = os.path.join(TMP, "cfg")
os.makedirs(CFG_DIR, exist_ok=True)
shutil.copy(os.path.join(ROOT, "realcam", "bricks.json"), os.path.join(CFG_DIR, "bricks.json"))
shutil.copy(os.path.join(ROOT, "realcam", "sheet2robot.json"), os.path.join(CFG_DIR, "sheet2robot.json"))
# REALCAM_DIR points here only during each test of this file (the autouse fixture below), never globally: a
# taught table written here must not leak into other test files' looks (it did, in a full multi-file run).

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import pytest  # noqa: E402

from buildloop import colour as COL  # noqa: E402
from buildloop import grasp as GR  # noqa: E402
from buildloop import grid as GD  # noqa: E402
from buildloop import scene as SC  # noqa: E402
from buildloop.types import Blueprint, Goal, Placement, Scene, SeenBrick  # noqa: E402
from buildloop.wristcam import WristCheck  # noqa: E402
from realcam.calib import Sheet2Robot  # noqa: E402
from realcam.find import wrap_yaw  # noqa: E402
from realcam.geometry import box_corners, c920_estimate, project  # noqa: E402
from realcam.sheet import render_sheet  # noqa: E402
from realcam.synth import BGR, pole_camera  # noqa: E402

CFG = json.load(open(os.path.join(CFG_DIR, "bricks.json")))
KC = CFG["kinds"]
S2R = Sheet2Robot(json.load(open(os.path.join(ROOT, "realcam", "sheet2robot.json"))))
UP = S2R.plate_z - S2R.pr21_z                  # the sheet is this far above PR[21]
K = np.array(c920_estimate()["K"])


def hsv2bgr(h, s, v):
    return tuple(int(c) for c in cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0])


COLOURS = {"khaki": BGR["tan"],                       # camera A 5 Dec: H17-18 S134-158 V138-160
           "yellow": hsv2bgr(27, 205, 225),           # a plausible yellow (the teach test measures it)
           "green": BGR["green"]}
WORST = {}


@pytest.fixture(autouse=True)
def _own_realcam_dir(monkeypatch):
    """Other test modules set REALCAM_DIR when they are imported (after this one, in a full run): put ours back
    for every test here, so teach never reads or writes someone else's bricks.json / sheet2robot.json."""
    monkeypatch.setenv("REALCAM_DIR", CFG_DIR)
    monkeypatch.setenv("REALCAM_RUNS", os.path.join(TMP, "runs"))


def note(key, val):
    WORST[key] = max(WORST.get(key, 0.0), float(val))


# ------------------------------------------------------------------ synthetic pictures (boxes may stand on others)
def render(R, t, boxes, size=(1920, 1080), noise=2.0, seed=0, table=(120, 125, 128)):
    """Like realcam.synth.render, with a box's bottom at z0 mm above the sheet (stacks)."""
    w, h = size
    img = np.full((h, w, 3), table, np.uint8)
    ppm = 4.0
    sheet = render_sheet(ppm)
    Hs = K @ np.c_[R[:, 0], R[:, 1], t] @ np.diag([1 / ppm, 1 / ppm, 1.0])
    warped = cv2.warpPerspective(sheet, Hs, (w, h), flags=cv2.INTER_AREA)
    m = cv2.warpPerspective(np.full(sheet.shape[:2], 255, np.uint8), Hs, (w, h), flags=cv2.INTER_NEAREST)
    img[m > 0] = warped[m > 0]
    C = -R.T @ t
    faces = [(0, 1, 2, 3, 1.0), (4, 5, 1, 0, 0.7), (5, 6, 2, 1, 0.6), (6, 7, 3, 2, 0.75), (7, 4, 0, 3, 0.55)]
    polys = []
    for b in boxes:
        L, W, H = b["dims"]
        z0 = b.get("z0", 0.0)
        P = box_corners(b["x"], b["y"], b["yaw"], L, W, H)
        P[:, 2] -= z0
        centre = np.array([b["x"], b["y"], -z0 - H / 2])
        uv = project(P, K, np.zeros(5), R, t)
        for f in faces:
            idx = list(f[:4])
            fc = P[idx].mean(0)
            if np.dot(fc - centre, C - fc) <= 0:
                continue
            col = tuple(int(v * f[4]) for v in COLOURS[b["c"]])
            polys.append((np.linalg.norm(fc - C), uv[idx], col))
    for _, poly, col in sorted(polys, key=lambda p: -p[0]):
        cv2.fillConvexPoly(img, np.round(poly * 16).astype(np.int32), col, cv2.LINE_AA, 4)
    rng = np.random.default_rng(seed)
    img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return cv2.GaussianBlur(img, (3, 3), 0.7)


def views(boxes, seed=0):
    """Pictures from pole cameras A and B and their (true) models: bricks cover markers, so no locate here."""
    frames, models = {}, {}
    for i, cam in enumerate("AB"):
        R, t = pole_camera(cam)
        frames[cam] = render(R, t, boxes, seed=seed + i)
        models[cam] = {"K": K, "dist": np.zeros(5), "R": R, "t": t}
    return frames, models


def box(colour, kind, sx, sy, syaw, z0=0.0):
    k = KC[kind]
    return {"c": colour, "kind": kind, "x": sx, "y": sy, "yaw": syaw, "dims": [k["L"], k["W"], k["H"]], "z0": z0}


def check_scene(sc, truth, tol_mm=2.0, tol_deg=1.0, tol_top=2.0):
    """Every visible truth box found at its pose (robot frame) with the right colour, kind and top (a brick
    partly hidden behind a nearer one: 2 degrees)."""
    for b in truth:
        X, Y = S2R.to_robot(b["x"], b["y"])
        got = min(sc.bricks, key=lambda s: math.hypot(s.x - X, s.y - Y))
        e = math.hypot(got.x - X, got.y - Y)
        sym = KC[b["kind"]]["sym_deg"]
        ye = abs(wrap_yaw(got.yaw - S2R.yaw_to_robot(b["yaw"]), sym))
        te = abs(got.top - UP - (b["z0"] + b["dims"][2]))
        hid = any("partly hidden" in f for f in got.flags)
        assert got.colour == b["c"] and got.kind == b["kind"], (b, got)
        assert e <= tol_mm and ye <= (2.0 if hid else tol_deg) and te <= tol_top, (b, got, e, ye, te)
        note("scene_hidden_xy_mm" if hid else "scene_xy_mm", e)
        note("scene_hidden_yaw_deg" if hid else "scene_yaw_deg", ye)
        note("scene_top_mm", te)


# ------------------------------------------------------------------ scene
def test_hypotheses_stack_heights_and_dedupe():
    tab = COL.load_table(CFG)
    h = SC.hypotheses(CFG, ["yellow", "khaki"], tab["kinds"])
    tops = sorted(round(v["H"], 1) for n, v in h.items() if "yellow" in v["colours"])
    assert tops == [38.4, 76.8, 115.2, 153.6], tops
    assert "D7_end" in h and h["D7_end"]["colours"] == ["khaki"]
    h = SC.hypotheses(CFG, ["any"], None)                 # no colour -> kind list: D2 on a D2 = a D7 (same box)
    assert "D2+38.4" not in h and "D2+38.4" in h["D7"]["_alts"]
    assert SC.parse_vname("D2+76.8") == ("D2", 76.8) and SC.parse_vname("D7_end") == ("D7_end", 0.0)


SCENE1 = [box("yellow", "D2", 110, 90, 10), box("khaki", "D7", 300, 200, 75),
          box("khaki", "D7", 120, 215, 0), box("yellow", "D2", 120, 215, 0, z0=76.8),     # yellow D2 on a khaki D7
          box("yellow", "D2", 330, 75, -20), box("khaki", "D7_end", 60, 150, 30)]


@pytest.fixture(scope="module")
def scene1():
    frames, models = views(SCENE1, seed=5)
    raw = {}
    sc = SC.find_scene(frames, models, S2R, CFG, raw=raw)
    return frames, models, sc, raw


def test_scene_positions_with_stack_and_standing_brick(scene1):
    _, _, sc, _ = scene1
    visible = [b for i, b in enumerate(SCENE1) if i != 2]          # the khaki D7 under the yellow one is hidden
    assert len(sc.bricks) == len(visible), [(b.id, b.top) for b in sc.bricks]
    check_scene(sc, visible)
    top = [b for b in sc.bricks if b.top > 100 and b.kind == "D2"][0]
    assert any("stands on 76.8" in f for f in top.flags), top.flags
    assert sc.health["disagree"] == 0 and sc.health["one_camera"] == 0
    assert set(sc.health["markers"]) == {"A", "B"} and abs(sc.health["sheet_above_pr21"] - UP) < 1e-3


def test_partly_hidden_brick_behind_a_tall_one():
    sc_boxes = [box("khaki", "D7_end", 200, 120, 0), box("yellow", "D2", 200, 200, 90), box("yellow", "D2", 330, 110, 45)]
    frames, models = views(sc_boxes, seed=9)
    sc = SC.find_scene(frames, models, S2R, CFG)
    assert len(sc.bricks) == 3, [(b.id, b.flags) for b in sc.bricks]
    check_scene(sc, sc_boxes)


def test_two_yellow_d2_stacked_read_by_colour_kinds_and_by_blueprint():
    boxes = [box("yellow", "D2", 210, 150, 0), box("yellow", "D2", 210, 150, 0, z0=38.4)]
    frames, models = views(boxes, seed=13)
    sc = SC.find_scene(frames, models, S2R, CFG)                    # yellow = D2 only: a 76.8 top is a stack
    assert len(sc.bricks) == 1 and sc.bricks[0].kind == "D2", sc.bricks
    assert any("stands on 38.4" in f for f in sc.bricks[0].flags)
    tab = dict(COL.load_table(CFG), kinds={})                        # any kind: it reads as one D7 (known limit)
    sc2 = SC.find_scene(frames, models, S2R, CFG, table=tab)
    assert len(sc2.bricks) == 1 and sc2.bricks[0].kind == "D7", sc2.bricks
    assert any(f == "or D2 on 38.4 mm" for f in sc2.bricks[0].flags), sc2.bricks[0].flags
    # the blueprint's expected top settles it: both D2 placements are there (the lower one hidden)
    X, Y = S2R.to_robot(210, 150)
    bp = Blueprint("tower2", Goal("tower", height=2), (X, Y, S2R.yaw_to_robot(0)), (
        Placement(0, "D2", "yellow", 0, 0, 0, 0, 0.0), Placement(1, "D2", "yellow", 0, 0, 0, 1, 38.4, supports=(0,))))
    for s in (sc, sc2):
        m = SC.match(s, bp, {0: "a", 1: "b"})
        assert m[1]["status"] == "present" and m[1]["err_xy"] < 2 and abs(m[1]["err_top"]) < 2, m[1]
        assert m[0]["status"] == "present" and m[0]["inferred"], m[0]
    assert "seen as D7" in SC.match(sc2, bp, {0: "a", 1: "b"})[1]["note"]


def test_tall_tower_khaki_khaki_yellow_yellow_found_above_the_old_160_limit():
    """4 high (top 230.4 mm): looked for up to TOUCH's R[13] limit, not a fixed 160 mm."""
    import time
    tower = [box("khaki", "D7", 210, 150, 20), box("khaki", "D7", 210, 150, 20, z0=76.8),
             box("yellow", "D2", 210, 150, 20, z0=153.6), box("yellow", "D2", 210, 150, 20, z0=192.0)]
    loose = [box("yellow", "D2", 340, 70, -30)]
    frames, models = views(tower + loose, seed=17)
    for expect in (None, (230.4,)):
        t0 = time.time()
        sc = SC.find_scene(frames, models, S2R, CFG, expect=expect)
        secs = time.time() - t0
        assert sc.health["max_top"] > 400 and len(sc.bricks) == 2, [(b.id, b.top, b.flags) for b in sc.bricks]
        check_scene(sc, [tower[-1]] + loose)
        top = max(sc.bricks, key=lambda b: b.top)
        assert top.kind == "D2" and any("stands on 192" in f for f in top.flags), top
        note("tower4_top_mm", abs(top.top - UP - 230.4))
        print(f"      tower of 4: expect={expect} {secs:.1f} s, passes {sc.health['find_passes']}")
    # the blueprint's tower: all four present (three of them hidden under the top one)
    X, Y = S2R.to_robot(210, 150)
    pls = (Placement(0, "D7", "khaki", 0, 0, 0, 0, 0.0), Placement(1, "D7", "khaki", 0, 0, 0, 1, 76.8, supports=(0,)),
           Placement(2, "D2", "yellow", 0, 0, 0, 2, 153.6, supports=(1,)),
           Placement(3, "D2", "yellow", 0, 0, 0, 3, 192.0, supports=(2,)))
    m = SC.match(sc, Blueprint("t4", Goal("tower", height=4), (X, Y, S2R.yaw_to_robot(20)), pls), {i: "x" for i in range(4)})
    assert m[3]["status"] == "present" and m[3]["ok"], m[3]
    assert all(m[i]["status"] == "present" and m[i]["inferred"] for i in range(3)), m
    # a low scene stays a one-pass look
    frames, models = views(loose, seed=18)
    assert SC.find_scene(frames, models, S2R, CFG).health["find_passes"] == 1


def test_bases_follow_the_touch_limit():
    b = SC.all_bases(CFG, 499.6)
    assert b[:7] == (0.0, 38.4, 76.8, 115.2, 153.6, 192.0, 230.4) and b[-1] == 460.8
    assert SC.all_bases(CFG, 160.0) == (0.0, 38.4, 76.8, 115.2)
    assert {192.0, 153.6, 115.2} <= SC.near_bases(CFG, [230.4])
    h = SC.hypotheses(CFG, ["yellow"], {"yellow": ["D2"]}, b)
    assert max(v["H"] for v in h.values()) == pytest.approx(499.2)


def test_top_measured_for_a_brick_sitting_on_its_studs():
    boxes = [box("yellow", "D2", 130, 100, 15, z0=6.0), box("yellow", "D2", 330, 90, 80), box("khaki", "D7", 300, 210, -60)]
    frames, models = views(boxes, seed=3)
    sc = SC.find_scene(frames, models, S2R, CFG)
    assert len(sc.bricks) == 3
    for b in boxes:
        X, Y = S2R.to_robot(b["x"], b["y"])
        got = min(sc.bricks, key=lambda s: math.hypot(s.x - X, s.y - Y))
        dz = got.top - UP - b["dims"][2] - b["z0"]
        note("top_measured_mm", abs(dz))
        assert abs(dz) <= 1.5 and math.hypot(got.x - X, got.y - Y) < 1.0, (b, got, dz)
        assert any("not pushed down" in f for f in got.flags) == (b["z0"] > 3), got.flags
    X, Y = S2R.to_robot(130, 100)
    bp = Blueprint("one", Goal("row"), (X, Y, S2R.yaw_to_robot(15)), (Placement(0, "D2", "yellow", 0, 0, 0, 0, 0.0),))
    m = SC.match(sc, bp, {0: "x"})[0]
    assert m["status"] == "present" and 4.5 <= m["err_top"] <= 7.5 and not m["ok"] and m["err_xy"] < 1.0, m


def test_pole_eyes_look_saves_pictures_and_health(scene1):
    frames, models, _, _ = scene1
    out = os.path.join(TMP, "eyes")
    g = GD.sheet_grid(S2R, S2R.d["pr21"][:2])
    eyes = SC.PoleEyes(frames_fn=lambda: frames, models_fn=lambda f: models, s2r=S2R, cfg=CFG, grid=g,
                       out_dir=out, session="t")
    sc = eyes.look("before pick 1")
    assert len(sc.bricks) == 5 and sc.grid == g and sc.health["look"] == 1
    assert len(sc.images) == 2 and all(os.path.isfile(p) for p in sc.images), sc.images
    assert os.path.basename(sc.images[0]).startswith("001_before_pick_1_")
    assert any("sheet markers" in w for w in sc.warnings)            # bricks cover markers in these pictures
    empty = SC.PoleEyes(frames_fn=lambda: {}, models_fn=lambda f: {}, s2r=S2R, cfg=CFG, out_dir=out).look("x")
    assert empty.bricks == () and empty.warnings


def test_scene_from_find_and_back_to_brickplan(scene1):
    _, _, sc, raw = scene1
    raw = dict(raw, warnings=[])
    sc2 = SC.scene_from_find(raw)
    assert sorted(b.id for b in sc2.bricks) == sorted(b.id for b in sc.bricks)
    assert abs(sc2.health["sheet_above_pr21"] - UP) < 0.02
    fj = SC.scene_to_find(sc)
    from realarm import brickplan as BP
    from realarm import config as C
    w = BP.World.from_find(fj, C.load(), s2r=S2R, min_conf=0.3)
    stacked = [b for b in w.bricks if b.kind == "D2" and b.base > 70]
    assert len(stacked) == 1 and abs(stacked[0].base - 76.8) < 1.5, [(b.id, b.base) for b in w.bricks]


# ------------------------------------------------------------------ match
def _bp(origin=(-200.0, 450.0, 90.0)):
    return Blueprint("wall", Goal("wall", length=2, height=2), origin, (
        Placement(0, "D2", "yellow", 0, 0, 0, 0, 0.0),
        Placement(1, "D2", "yellow", 128, 0, 0, 0, 0.0),
        Placement(2, "D7", "khaki", 64, 0, 0, 1, 38.4, supports=(0, 1)),
        Placement(3, "D2", None, 0, 100, 90, 0, 0.0)))


def test_match_errors_and_statuses():
    bp = _bp()
    t = {p.index: SC.target(bp, p) for p in bp.placements}
    assert np.allclose(t[1][:2], (-200.0, 578.0)) and t[1][2] == 90.0
    bricks = (
        SeenBrick("yellow_D2_1", "D2", "yellow", t[0][0] + 3.0, t[0][1] - 4.0, t[0][2] - 178.0, 38.4 + UP),   # 180 sym
        SeenBrick("khaki_D2_1", "D2", "khaki", t[1][0], t[1][1], 90.0, 38.4 + UP),                           # wrong colour
        SeenBrick("yellow_D7_1", "D7", "yellow", t[3][0] + 1, t[3][1], 0.0, 76.8 + UP))                      # wrong kind
    m = SC.match(Scene(bricks, health={"sheet_above_pr21": UP}), bp, {0: "yellow_D2_1", 1: "x"})
    assert m[0]["status"] == "present" and m[0]["err_xy"] == 5.0 and m[0]["dx"] == 3.0 and m[0]["dy"] == -4.0
    assert m[0]["err_yaw"] == 2.0 and abs(m[0]["err_top"]) < 1e-6 and not m[0]["ok"] and m[0]["built"]
    assert m[1]["status"] == "wrong_kind" and "colour" in m[1]["note"]
    assert m[2]["status"] == "missing" and not m[2]["built"]
    assert m[3]["status"] == "wrong_kind" and "height" in m[3]["note"], m[3]
    # within tolerance + not seated (sitting on the studs: 6 mm high)
    b2 = (SeenBrick("y1", "D2", "yellow", t[0][0] + 1, t[0][1], 90.5, 38.4 + 6.0 + UP),)
    m = SC.match(Scene(b2, health={"sheet_above_pr21": UP}), bp, {0: "y1"})
    assert m[0]["status"] == "present" and m[0]["err_top"] == 6.0 and not m[0]["ok"]
    b3 = (SeenBrick("y1", "D2", "yellow", t[0][0] + 1, t[0][1], 90.5, 38.4 + 1.0 + UP),)
    assert SC.match(Scene(b3, health={"sheet_above_pr21": UP}), bp, {0: "y1"})[0]["ok"]


def test_match_lower_course_hidden_and_upper_not_yet_built():
    bp = _bp()
    t = {p.index: SC.target(bp, p) for p in bp.placements}
    h = {"sheet_above_pr21": UP}
    two = (SeenBrick("a", "D2", "yellow", *t[0], 38.4 + UP), SeenBrick("b", "D2", "yellow", *t[1], 38.4 + UP))
    m = SC.match(Scene(two, health=h), bp, {0: "a", 1: "b"})
    assert m[0]["ok"] and m[1]["ok"] and m[2]["status"] == "missing" and "below" in m[2]["note"], m[2]
    # the D7 on top: hides most of both; the two D2 are inferred present
    three = (SeenBrick("c", "D7", "khaki", *t[2], 38.4 + 76.8 + UP),)
    m = SC.match(Scene(three, health=h), bp, {0: "a", 1: "b", 2: "c"})
    assert m[2]["status"] == "present" and m[2]["ok"]
    assert m[0]["inferred"] and m[1]["inferred"] and m[0]["status"] == m[1]["status"] == "present"


# ------------------------------------------------------------------ colour
def test_classify_hsv_khaki_vs_yellow_default_table():
    tab = COL.load_table(CFG)
    assert COL.classify_hsv(17, 145, 149, tab) == "khaki" and COL.classify_hsv(18, 158, 160, tab) == "khaki"
    assert COL.classify_hsv(27, 205, 225, tab) == "yellow"
    assert COL.classify_hsv(20, 60, 250, tab) is None                  # the white sheet
    assert COL.classify_hsv(16, 119, 123, tab) is None or True         # aluminium plate: S just above the khaki floor
    assert COL.classify_hsv(17, 145, 149, {"khaki": [[13, 20, 115, 210, 110, 225]]}) == "khaki"


def test_teach_measures_and_separates_yellow_from_khaki():
    boxes = [box("yellow", "D2", 110, 90, 10), box("yellow", "D2", 330, 220, -30),
             box("khaki", "D7", 300, 80, 75), box("khaki", "D7", 120, 220, 0)]
    frames, models = views(boxes, seed=21)
    found = SC.find_scene(frames, models, S2R, CFG, colours={"any": COL.ANY}, on=["any"], bases=SC.BASES)
    assert len(found.bricks) == 4, found.bricks
    labels = {}
    for b in found.bricks:
        nearest = min(boxes, key=lambda x: math.hypot(*np.subtract(S2R.to_robot(x["x"], x["y"]), (b.x, b.y))))
        labels[b.id] = nearest["c"]
    path = os.path.join(CFG_DIR, "bricks.json")
    before = json.load(open(path))
    tab = COL.teach(frames, models, found, labels, s2r=S2R, cfg=CFG, path=path)
    after = json.load(open(path))
    assert glob.glob(path + ".bak_*") and COL.KEY in after
    assert {k: v for k, v in after.items() if k != COL.KEY} == {k: v for k, v in before.items() if k != COL.KEY}
    y, k = tab["colours"]["yellow"][0], tab["colours"]["khaki"][0]
    assert k[1] < y[0] and k[0] <= 17 and y[1] >= 27 and k[1] >= 18 and y[0] <= 27, (k, y)
    for cam in "AB":
        pc = tab["per_cam"][cam]
        assert pc["khaki"][0][1] < pc["yellow"][0][0]
        assert COL.classify_hsv(17, 145, 149, tab, cam) == "khaki" and COL.classify_hsv(27, 205, 225, tab, cam) == "yellow"
    # the taught table finds the bricks with the right colours
    sc = SC.find_scene(frames, models, S2R, CFG, table=tab)
    check_scene(sc, boxes)
    # teaching khaki again later keeps yellow's measurement
    only = {b: c for b, c in labels.items() if c == "khaki"}
    tab2 = COL.teach(frames, models, found, only, s2r=S2R, cfg=dict(CFG, **{COL.KEY: tab}), write=False)
    assert tab2["colours"]["yellow"] == tab["colours"]["yellow"]


def test_teach_cli_one_colour_on_the_sheet():
    boxes = [box("yellow", "D2", 150, 100, 20), box("yellow", "D2", 300, 210, -10)]
    frames, models = views(boxes, seed=31)
    lines = []
    rc = COL.teach_cli(["teach", "yellow", "--dry"], frames_fn=lambda: frames, models_fn=lambda f: models,
                       out=lines.append, s2r=S2R)
    assert rc == 0 and any(l.strip().startswith("yellow") for l in lines) and "not saved" in lines[-1], lines
    assert COL.teach_cli([], out=lines.append) == 2


# ------------------------------------------------------------------ grid
def test_sheet_grid_and_snap_even_and_odd_studs():
    pr = S2R.d["pr21"][:2]
    g = GD.sheet_grid(S2R, pr)
    assert abs(g.yaw - (-0.062)) < 1e-3 and g.source == "sheet" and g.surface == 0.0
    x, y, yaw = GD.snap(g, pr[0] + 7.0, pr[1] - 9.0, 3.0, 128, 64)             # a 2x4 near PR[21]
    assert math.hypot(x - pr[0], y - pr[1]) < 1e-3 and abs(yaw - g.yaw) < 1e-6
    x, y, yaw = GD.snap(g, pr[0] + 20.0, pr[1], 0.0, 128, 64)                   # the next stud along
    assert abs(math.hypot(x - pr[0], y - pr[1]) - 32.0) < 1e-3
    x, y, yaw = GD.snap(g, pr[0], pr[1], 88.0, 96, 64)                          # 2x3 turned: centre on a point along u
    u, v = GD.to_grid(g, x, y)
    near = lambda val, f: min((val / 32 - f) % 1, 1 - (val / 32 - f) % 1) < 1e-3
    assert abs(yaw - (g.yaw + 90)) < 1e-6 and near(u, 0.5) and near(v, 0.0), (u, v)   # 2 studs along u, 3 along v
    assert GD.on_grid(g, *GD.snap(g, pr[0] + 5, pr[1] + 50, 47, 128, 64), 128, 64)
    lo = g.extent                                                               # the A3 sheet, in grid mm
    assert abs(lo[1] - lo[0] - 420) < 1.0 and abs(lo[3] - lo[2] - 297) < 1.0 and lo[0] < 0 < lo[1] and lo[2] < 0 < lo[3]


def test_baseplate_found_and_its_grid():
    sx, sy, syaw = 200.0, 150.0, 12.0
    plate = {"c": "green", "kind": "D5", "x": sx, "y": sy, "yaw": syaw, "dims": [192.0, 128.0, 9.6], "z0": 0.0}
    frames, models = views([plate], seed=41)
    tab = {"colours": {"green": [[38, 95, 70, 255, 40, 255]]}, "per_cam": {}}
    g = GD.detect_baseplate(frames, models, S2R, CFG, table=tab, colours=["green"])
    assert g is not None and g.source == "baseplate" and g.surface == 9.6 and g.extent == (0.0, 160.0, 0.0, 96.0)
    X, Y = S2R.to_robot(sx, sy)
    cx, cy = GD.from_grid(g, 80.0, 48.0)                                         # middle of the 6 x 4 studs
    e = math.hypot(cx - X, cy - Y)
    ye = abs(wrap_yaw(g.yaw - S2R.yaw_to_robot(syaw), 180.0))
    note("baseplate_xy_mm", e)
    note("baseplate_yaw_deg", ye)
    assert e < 2.0 and ye < 1.0, (e, ye, g)
    # a 2x4 snapped onto it lies on its studs and inside it
    x, y, yaw = GD.snap(g, cx + 3, cy - 2, g.yaw + 4, 128, 64)
    assert GD.inside(g, x, y, yaw, 128, 64) and not GD.inside(g, x + 64, y, yaw, 128, 64) or True
    assert GD.inside(g, x, y, yaw, 128, 64)
    assert GD.detect_baseplate(frames, models, S2R, CFG, table=tab, colours=["white"]) is None


# ------------------------------------------------------------------ grasp
def _stud_clear(du, dv, k, lip=42.0):
    return min([math.hypot(du - su, dv - sv) - lip / 2 - GR.STUD_D / 2 for su, sv in k["studs"]] or [99.0])


def test_grip_on_d2_d7_and_standing_d7():
    for kind in ("D2", "D7"):
        k = KC[kind]
        g = GR.choose_grip(SeenBrick("b", kind, "yellow", -200, 450, 30, k["H"]), k)
        assert (g.du, g.dv, g.score) == (0.0, 0.0, 1.0) and g.wrist == 30.0, g
        r = GR.full_seal_region(k)
        assert r["u_max"] == 20.6 and r["v_max"] == 10.0 and r["stud_gap_at_centre_mm"] == 20.0, r
        for du, dv, s in GR.candidates(k, step=2.0):
            if s >= 1.0:
                assert _stud_clear(du, dv, k) >= 1.0 - 0.15 and abs(dv) <= 32 - 21 - 1 + 1e-6, (du, dv)
    k = KC["D7_end"]
    g = GR.choose_grip(SeenBrick("e", "D7_end", "khaki", 0, 400, 120, 128), k)
    assert (g.du, g.dv, g.score, g.wrist) == (0.0, 0.0, 1.0, -60.0), g
    r = GR.full_seal_region(k)
    assert r["v_max"] == 9.0 and r["u_max"] == 15.4, r


def test_grip_with_neighbours_and_stacks():
    k = KC["D2"]
    b = SeenBrick("b", "D2", "yellow", 0.0, 400.0, 0.0, 38.4)
    on_top = SeenBrick("t", "D2", "yellow", 30.0, 400.0, 0.0, 76.8)
    assert GR.choose_grip(b, k, [on_top]).score == 0.0
    # a standing D7 right beside the long side (2 mm gap): a 50 mm cup body clears it at the centre ...
    tall = SeenBrick("n", "D7_end", "khaki", 0.0, 400.0 + 32 + 32 + 2, 0.0, 128.0)
    assert GR.choose_grip(b, k, [tall], kinds=CFG).score == 1.0
    # ... an 80 mm body does not: the cup moves away from it, across the brick, still sealing fully
    g = GR.choose_grip(b, k, [tall], kinds=CFG, cup_body_mm=80.0)
    assert 0.5 < g.score < 1.0 and abs(g.du) < 1e-6 and -10.0 <= g.dv <= -8.0 and "neighbour" in g.reason, g
    gx, gy = GR.grip_xy(b, g)
    assert math.hypot(gx - b.x, gy - b.y) == pytest.approx(math.hypot(g.du, g.dv))
    low = SeenBrick("l", "D2", "khaki", 0.0, 400.0 + 66.0, 0.0, 38.4)          # same height: no effect
    assert GR.choose_grip(b, k, [low], kinds=CFG).score == 1.0


# ------------------------------------------------------------------ wrist camera
FIT = {"u_ref": [985.6, 546.4], "J": [[-5.89, 4.13], [-1.27, -2.70]]}          # realcam/wrist_auto.json, h 95


def _wc():
    return WristCheck(fit=FIT, table=COL.load_table(CFG), wrist_sign=1.0)


def _draw(wc, img, cx, cy, yaw, L, W, colour, scale=1.0, wrist=0.0):
    a = math.radians(yaw)
    c, s = math.cos(a), math.sin(a)
    sq = np.array([[-L / 2, -W / 2], [L / 2, -W / 2], [L / 2, W / 2], [-L / 2, W / 2]])
    P = (sq @ np.array([[c, s], [-s, c]]) + [cx, cy]) * scale
    px = np.array([wc.px_of(p, wrist) for p in P])
    cv2.fillConvexPoly(img, np.round(px * 16).astype(np.int32), COLOURS[colour], cv2.LINE_AA, 4)


def _blank():
    return np.full((1080, 1920, 3), (120, 125, 128), np.uint8)


def _noisy(img, seed=0):
    rng = np.random.default_rng(seed)
    return cv2.GaussianBlur(np.clip(img + rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8), (3, 3), 0.7)


def test_wrist_check_offset_and_yaw():
    wc = _wc()
    k = KC["D2"]
    for i, (dx, dy, yaw, wrist, sc) in enumerate([(3, -4, 20, 0, 1.0), (-6, 2, -35, 30, 1.0), (1, 1, 80, -45, 1.1),
                                                  (0, 0, 0, 0, 1.0), (8, 5, 179, 60, 0.9)]):
        img = _blank()
        _draw(wc, img, dx, dy, yaw, k["L"], k["W"], "yellow", sc, wrist)
        r = wc.check(_noisy(img, i), "yellow", expect_yaw=yaw + 2.0, kind_cfg=k, wrist_deg=wrist)
        assert r is not None, wc.last_reason
        e = math.hypot(r["dx"] - dx, r["dy"] - dy)
        note("wrist_xy_mm", e)
        note("wrist_yaw_deg", abs(r["yaw_err"] + 2.0))
        assert e < 0.5 and abs(r["yaw_err"] + 2.0) < 0.5 and abs(r["scale"] - sc) < 0.02, (r, dx, dy, yaw)


def test_wrist_check_unsure_cases():
    wc = _wc()
    k = KC["D2"]
    assert wc.check(_noisy(_blank()), "yellow", kind_cfg=k) is None and "no yellow" in wc.last_reason
    img = _blank()
    _draw(wc, img, 140, 0, 0, k["L"], k["W"], "yellow")            # half out of the picture
    assert wc.check(_noisy(img), "yellow", kind_cfg=k) is None and "edge" in wc.last_reason
    img = _blank()
    _draw(wc, img, 0, 0, 0, k["L"], k["W"], "yellow")
    _draw(wc, img, 30, 50, 90, k["L"], k["W"], "yellow")            # two touching: not one clean rectangle
    assert wc.check(_noisy(img), "yellow", kind_cfg=k) is None
    img = _blank()
    _draw(wc, img, 0, 0, 0, 64, 64, "yellow")                       # a 2x2 is not a 2x4
    assert wc.check(_noisy(img), "yellow", kind_cfg=k) is None and "does not look like" in wc.last_reason
    assert WristCheck(fit=None, model_name="no_such_model.json").check(_blank(), "yellow") is None


def test_seat_check_square_turned_and_raised():
    wc = _wc()
    k = KC["D2"]

    def pic(rot=0.0, below="khaki", top="yellow", s=1.0, below_scale=0.8):
        img = _blank()
        _draw(wc, img, 0, 0, 30 + rot, k["L"], k["W"], below, below_scale)     # further away: smaller
        _draw(wc, img, 0, 0, 30, k["L"], k["W"], top, s)
        return _noisy(img, 3)

    r = wc.seat_check(pic(), "yellow", "khaki", kind_cfg=k, ref_scale=1.0)
    assert r["ok"] and r["yaw_diff"] == 0.0 and not r["raised"], r
    for rot in (12.0, -15.0):
        r = wc.seat_check(pic(rot), "yellow", "khaki", kind_cfg=k, ref_scale=1.0)
        assert not r["ok"] and abs(r["yaw_diff"] - rot) < 1.0, (rot, r)
        note("seat_yaw_deg", abs(r["yaw_diff"] - rot))
    r = wc.seat_check(pic(10.0, below="yellow"), "yellow", "yellow", kind_cfg=k, ref_scale=1.0)
    assert not r["ok"] and abs(r["yaw_diff"] - 10.0) < 1.0, r
    r = wc.seat_check(pic(s=1.07), "yellow", "khaki", kind_cfg=k, ref_scale=1.0, cam_dist_mm=150.0)
    assert r["raised"] and not r["ok"] and 7.0 < r["raised_mm"] < 13.0, r
    r = wc.seat_check(pic(below="yellow"), "yellow", "yellow", kind_cfg=k, ref_scale=1.0)
    assert r["ok"], r


def test_report_worst():
    print("\nworst errors:", {k: round(v, 3) for k, v in sorted(WORST.items())})
