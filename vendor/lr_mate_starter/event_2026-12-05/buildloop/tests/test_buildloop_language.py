"""buildloop language: words -> Goal (goal.py), Goal -> Blueprint -> brickplan build file (structures.py), and the
voice wrapper (voice.py).  Every design is planned through realarm.brickplan.plan_build on a synthetic World
(validate included).  No camera, no robot, no network.

    cd /home/claude/kit && python3 -m pytest -q tests/test_buildloop_language.py
"""
from __future__ import annotations

import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from buildloop import goal as G  # noqa: E402
from buildloop import structures as S  # noqa: E402
from buildloop import voice as V  # noqa: E402
from buildloop.types import SHAPES, Goal, Grid, SeenBrick  # noqa: E402
from realarm import brickplan as BP  # noqa: E402
from realarm import config as C  # noqa: E402

KINDS = BP.load_kinds(os.path.join(ROOT, "realcam", "bricks.json"))
K = KINDS["kinds"]
CFG = C.load()
LIMITS = S.default_limits(CFG)
PR21 = tuple(LIMITS["pr21_xy"])
HACK = [("D7", "tan", 2), ("D2", "yellow", 2)]              # the 5 Dec table: two khaki tall, two yellow


# ----------------------------------------------------------------------------- synthetic tables
SPOTS = [(x, y) for y in (170.0, 240.0, 660.0) for x in (-460.0, -320.0, -180.0, -40.0, 100.0)]   # 12 mm apart


def stock(spec, spots=SPOTS):
    """SeenBricks lying flat away from the build area: spec = [(kind, colour, count), ...]."""
    out, i = [], 0
    for kind, colour, n in spec:
        for j in range(n):
            x, y = spots[i]
            i += 1
            out.append(SeenBrick(f"{colour}_{kind}_{j + 1}", kind, colour, x, y, 0.0, K[kind]["H"]))
    return out


def seen(bid, kind, colour, x, y, yaw=0.0, base=0.0):
    return SeenBrick(bid, kind, colour, x, y, yaw, base + K[kind]["H"])


def world(inv, built=()):
    bricks = [BP.Brick(b.id, b.kind, b.colour, b.x, b.y, b.yaw, max(0.0, b.top - K[b.kind]["H"]), K[b.kind])
              for b in inv]
    return BP.World(bricks + list(built), CFG, KINDS)


def design(text, spec=HACK, inv=None, **kw):
    inv = stock(spec) if inv is None else inv
    return S.design(G.parse(text), inv, KINDS, LIMITS, **kw), inv


def check_studs(bp):
    """Independent of the design code: every placement against each of its supports with brickplan.stud_check,
    in robot coordinates."""
    bricks = {}
    plate = None
    if bp.surface == "baseplate":
        x, y, yaw = bp.origin
        plate = BP.Brick("baseplate", "D5", "white", x, y, yaw, 0.0, KINDS["baseplate"], fixed=True)
    for p in bp.placements:
        x, y, yaw = S.to_robot(bp.origin, p.u, p.v, p.yaw)
        b = BP.Brick(f"p{p.index}", p.kind, p.colour or "?", x, y, yaw, p.base, K[p.kind])
        bricks[p.index] = b
        lows = [bricks[j] for j in p.supports]
        if p.level == 0:
            assert not p.supports, p
            assert abs(p.base - (9.6 if plate else 0.0)) < 0.01, p
            if plate is not None:
                lows = [plate]
        else:
            assert p.supports, f"placement {p.index} ({p.note}) floats"
            assert all(abs(bricks[j].top - p.base) < 0.01 for j in p.supports)
        for lo in lows:
            r = BP.stud_check(b, lo)
            assert r["ok"] and r["engaged"] >= 2, (p, lo.id, r)


def plan_whole(bp, inv, built=()):
    spec = S.to_spec(bp)
    w = world(inv, built)
    assert S.mark_built(w, spec["built"]) == len(spec["built"])
    plan = BP.plan_build(w, spec)
    mv = plan["bricks"]["moves"]
    assert len(mv) == len(bp.placements)
    for p, m in zip(bp.placements, mv):
        assert abs(m["place_top"] - (p.base + K[p.kind]["H"])) < 0.05, (p, m)
        assert abs(m["to"][0] - S.to_robot(bp.origin, p.u, p.v)[0]) < 0.11
    assert plan["bricks"]["summary"]["checked_moves"] == 6 * len(mv)      # realarm.validate ran
    return plan


# ----------------------------------------------------------------------------- the parser
PARSE_CASES = [
    ("build a wall 4 bricks long", dict(shape="wall", length=4, height=1, bond="running")),
    ("Build a wall four bricks long.", dict(shape="wall", length=4, height=1)),
    ("robot, build a wall three long", dict(shape="wall", length=3)),
    ("make a tower four high", dict(shape="tower", height=4)),
    ("build a tower 4 bricks high", dict(shape="tower", height=4)),
    ("a tower three tall", dict(shape="tower", height=3)),
    ("stack them", dict(shape="tower", extras={"all": True})),
    ("stack them up", dict(shape="tower", extras={"all": True})),
    ("4 brick tower, khaki on the bottom", dict(shape="tower", height=4, colours=("khaki",),
                                                extras={"colour_at": "bottom"})),
    ("tower of 3 with yellow on top", dict(shape="tower", height=3, colours=("yellow",), extras={"colour_at": "top"})),
    ("put the yellow brick on top of the khaki one", dict(shape="tower", height=2, colours=("khaki", "yellow"))),
    ("add an arch", dict(shape="arch", on_existing=True)),
    ("build an arch", dict(shape="arch", on_existing=False, height=1)),
    ("make an archway with pillars two high", dict(shape="arch", height=2)),
    ("build a house", dict(shape="house", length=2, height=2)),
    ("make me a big house with a roof", dict(shape="house", length=3, extras={"roof": True})),
    ("build a house with no door, two courses high", dict(shape="house", height=2, extras={"door": False})),
    ("a row of 3 yellow bricks", dict(shape="row", length=3, colours=("yellow",))),
    ("lay out five bricks in a line", dict(shape="row", length=5)),
    ("rotate the yellow brick 90 degrees", dict(shape="rotate", colours=("yellow",), extras={"deg": 90.0})),
    ("turn the khaki brick around", dict(shape="rotate", colours=("khaki",), extras={"deg": 180.0})),
    ("rotate the yellow one 45 degrees clockwise", dict(shape="rotate", extras={"deg": -45.0})),
    ("give the tall brick a quarter turn", dict(shape="rotate", kinds=("D7",), extras={"deg": 90.0})),
    ("move the khaki brick to the left", dict(shape="move", colours=("khaki",),
                                              extras={"direction": "left", "distance_mm": 100.0})),
    ("move the yellow brick 5 cm towards the robot", dict(shape="move", extras={"direction": "towards",
                                                                                "distance_mm": 50.0})),
    ("slide the yellow brick 2 studs right", dict(shape="move", extras={"direction": "right", "distance_mm": 64.0})),
    ("move the yellow brick back to the middle", dict(shape="move", extras={"to_centre": True})),
    ("knock it down", dict(shape="unstack")),
    ("take it apart", dict(shape="unstack")),
    ("ok robot, dismantle the tower", dict(shape="unstack")),
    ("build the robot", dict(shape="figure", kinds=("E1", "E2", "E3"))),
    ("assemble the little robot figure", dict(shape="figure")),
    ("build a tower on the baseplate", dict(shape="tower", origin="baseplate", on_existing=False)),
    ("build a wall two courses high", dict(shape="wall", height=2, length=4)),
    ("wall 4 long, two courses high, stack bond", dict(shape="wall", length=4, height=2, bond="stack")),
    ("build a wall 4x2", dict(shape="wall", length=4, height=2)),
    ("build a 3 by 2 wall", dict(shape="wall", length=3, height=2)),
    ("build a fence of five tall bricks", dict(shape="wall", length=5, height=1, kinds=("D7",))),
    ("a tower of 3 tall bricks", dict(shape="tower", height=3, kinds=("D7",))),
    ("build a tower at 100, 450", dict(shape="tower", height=2, origin="here 100,450")),
    ("build a wall 3 long turned 90 degrees", dict(shape="wall", length=3, yaw=90.0)),
    ("4 high", dict(shape="tower", height=4)),
    ("make a wall of short bricks, a single course", dict(shape="wall", height=1, kinds=("D2",))),
]


@pytest.mark.parametrize("text,want", PARSE_CASES, ids=[c[0] for c in PARSE_CASES])
def test_parse(text, want):
    g = G.parse(text)
    assert g.shape in SHAPES and g.text == text
    for k, v in want.items():
        if k == "extras":
            for ek, ev in v.items():
                assert g.extras.get(ek) == ev, (k, ek, g.extras)
        else:
            assert getattr(g, k) == v, (k, getattr(g, k), g)
    assert 1 <= g.length <= 8 and 1 <= g.height <= 8
    s = G.describe(g)
    assert s.endswith(".") and len(s) < 200 and "\n" not in s


@pytest.mark.parametrize("text,words", [
    ("make a sandwich", "tower, a wall, an arch, a house or a row"),
    ("", "did not hear"),
    ("build a tower 12 high", "8 is the most"),
    ("move the yellow brick", "Where should I move it"),
    ("hello there", "Which one?"),
])
def test_parse_errors_are_sentences(text, words):
    with pytest.raises(G.ParseError) as e:
        G.parse(text)
    msg = str(e.value)
    assert words in msg and msg[0].isupper() and msg.rstrip().endswith((".", "?"))


def test_describe_reads_back_plainly():
    assert G.describe(G.parse("build a wall 4 bricks long")) == \
        "Building a wall 4 bricks long, one course, running bond, at the sheet centre."
    assert G.describe(G.parse("4 brick tower, khaki on the bottom")) == \
        "Building a tower 4 bricks high, khaki on the bottom, at the sheet centre."
    assert "anticlockwise" in G.describe(G.parse("rotate the yellow brick 90 degrees"))
    assert "on the baseplate" in G.describe(G.parse("build a tower on the baseplate"))


def test_llm_used_only_when_rules_fail_and_checked_strictly():
    calls = []

    def fake(ans):
        def f(prompt):
            calls.append(prompt)
            return ans
        return f
    g = G.parse("build a wall 4 bricks long", llm=fake('{"shape": "tower"}'))
    assert g.shape == "wall" and not calls                                    # rules first
    g = G.parse("erect a small pyramid-ish thing", llm=fake(
        'Sure! {"shape": "tower", "height": 3, "colours": ["yellow"], "kinds": ["d2"]}'))
    assert (g.shape, g.height, g.colours, g.kinds, g.extras.get("from_llm")) == ("tower", 3, ("yellow",), ("D2",), True)
    assert "JSON" in calls[-1] and "pyramid" in calls[-1]
    for bad in ('{"shape": "castle"}', '{"shape": "tower", "height": 9}', '{"shape": "tower", "height": "4"}',
                '{"shape": "tower", "height": true}', '{"shape": "wall", "length": 2.5}',
                '{"shape": "tower", "rm": "-rf"}', '{"shape": "tower", "origin": "anywhere"}',
                '{"shape": "move", "extras": {"direction": "up"}}', 'no json here', '[1, 2]',
                '{"shape": "tower", "extras": {"x": [1, 2]}}'):
        with pytest.raises(G.ParseError):
            G.parse("erect a small pyramid-ish thing", llm=fake(bad))

    def boom(prompt):
        raise TimeoutError("15 s")
    with pytest.raises(G.ParseError) as e:
        G.parse("erect a small pyramid-ish thing", llm=boom)
    assert "Which one?" in str(e.value)


def test_openai_llm_only_with_a_key(monkeypatch):
    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    assert G.openai_llm() is None
    monkeypatch.setenv("OPENAI_API_KEY", "sk-test-not-used")
    f = G.openai_llm()
    assert callable(f)                                                        # never called: no network in tests


# ----------------------------------------------------------------------------- designs
DESIGN_CASES = [
    ("build a wall 4 bricks long", HACK),
    ("make a tower four high", HACK),
    ("build an arch", HACK),
    ("build a wall 2 long 2 high", HACK),
    ("stack them", HACK),
    ("a row of 2 yellow bricks", HACK),
    ("put the yellow brick on top of the khaki one", HACK),
    ("build a wall 4 long two courses high", [("D2", "yellow", 7)]),
    ("build a wall 3 long 3 high", [("D2", "yellow", 8)]),
    ("build a wall 3 long 3 high stack bond", [("D2", "yellow", 9)]),
    ("build a wall 3 long two courses high", [("D7", "tan", 3), ("D2", "yellow", 2)]),
    ("build a house", [("D2", "yellow", 11)]),
    ("build a house with no door", [("D2", "yellow", 12)]),
    ("build a house with a roof", [("D2", "yellow", 11), ("D4", "tan", 4)]),
    ("build a big house, one course high", [("D2", "yellow", 9)]),
    ("make an arch with pillars two high", [("D7", "tan", 2), ("D2", "yellow", 3)]),
    ("build a tower 3 high on the baseplate", HACK),
    ("build a wall 2 long on the baseplate", HACK),
    ("build a wall 3 long turned 90 degrees", HACK),
    ("build a tower of 3 at -250, 420", HACK),
]


@pytest.mark.parametrize("text,spec", DESIGN_CASES, ids=[c[0] for c in DESIGN_CASES])
def test_design_sits_on_studs_and_plans(text, spec):
    bp, inv = design(text, spec)
    assert not bp.problems, bp.problems
    assert [p.index for p in bp.placements] == list(range(len(bp.placements)))
    levels = [p.level for p in bp.placements]
    assert levels == sorted(levels)                                           # bottom-up
    check_studs(bp)
    plan_whole(bp, inv)
    assert sum(bp.needs.values()) == len(bp.placements)


def test_wall_4x1_wall_4x2_tower_4_arch_geometry():
    bp, _ = design("build a wall 4 bricks long")
    assert [(p.u, p.v, p.yaw, p.level) for p in bp.placements] == \
        [(-195.0, 0, 0, 0), (-65.0, 0, 0, 0), (65.0, 0, 0, 0), (195.0, 0, 0, 0)]
    assert [p.kind for p in bp.placements] == ["D7", "D7", "D2", "D2"]       # farthest from the robot first
    bp, _ = design("build a wall 4 long 2 high", [("D2", "yellow", 7)])
    assert [(p.u, p.level) for p in bp.placements] == \
        [(-195.0, 0), (-65.0, 0), (65.0, 0), (195.0, 0), (-130.0, 1), (0.0, 1), (130.0, 1)]
    assert [p.supports for p in bp.placements[4:]] == [(0, 1), (1, 2), (2, 3)]
    bp, _ = design("make a tower four high")
    assert [(p.kind, p.colour, p.u, p.v, p.level, p.base) for p in bp.placements] == \
        [("D7", "tan", 0, 0, 0, 0.0), ("D7", "tan", 0, 0, 1, 76.8), ("D2", "yellow", 0, 0, 2, 153.6),
         ("D2", "yellow", 0, 0, 3, 192.0)]                                    # khaki, khaki, yellow, yellow
    bp, _ = design("build an arch")
    assert [(p.kind, p.u, p.v, p.yaw, p.level, p.base) for p in bp.placements] == \
        [("D7", -96.0, 0, 0, 0, 0.0), ("D7", 96.0, 0, 0, 0, 0.0), ("D2", 0.0, 0, 0, 1, 76.8)]
    assert bp.placements[2].supports == (0, 1)
    assert bp.origin == (round(PR21[0], 3), round(PR21[1], 3), 0.0)


def test_khaki_on_the_bottom_and_colour_requests():
    bp, _ = design("4 brick tower, yellow on the bottom")
    assert bp.placements[0].colour == "yellow" and not bp.problems           # colour wins over weight
    bp, _ = design("a row of 2 khaki bricks")
    assert {p.colour for p in bp.placements} == {"tan"} and not bp.problems  # khaki = the cameras' "tan"
    bp, _ = design("a row of 3 yellow bricks")
    assert "needs 3 yellow D2, 2 seen" in bp.problems


def test_one_brick_at_a_time_like_the_loop():
    """The loop: look, plan ONE placement, place it, look again.  Built bricks are marked fixed in each new World."""
    for text, spec in (("build a wall 4 long two courses high", [("D2", "yellow", 7)]),
                       ("build a house", [("D2", "yellow", 11)]), ("build an arch", HACK),
                       ("build a tower 3 high on the baseplate", HACK)):
        bp, inv = design(text, spec)
        left = list(inv)
        built, picks = [], {}
        for p in bp.placements:
            cand = [b for b in left if b.kind == p.kind and (p.colour is None or b.colour == p.colour)]
            picks[p.index] = cand[0].id
            spec_ = S.to_spec_step(bp, p.index, picks)
            assert len(spec_["placements"]) == 1 and spec_["built"] == [picks[i] for i in range(p.index)]
            assert spec_["placements"][0]["at"] == [p.u, p.v] and spec_["origin"] == S.to_spec(bp)["origin"]
            w = world(left, built)
            assert S.mark_built(w, spec_["built"]) == len(built)
            plan = BP.plan_build(w, spec_)
            m = plan["bricks"]["moves"][0]
            assert m["brick"] == picks[p.index] and abs(m["place_top"] - p.base - K[p.kind]["H"]) < 0.05
            if p.level > 0:
                assert sorted(m["on"]) == sorted(picks[j] for j in p.supports), (m["on"], p)
                assert all(s["engaged"] >= 2 for s in m["studs"])
            x, y, yaw = m["to"]
            left = [b for b in left if b.id != picks[p.index]]
            built.append(BP.Brick(picks[p.index], p.kind, p.colour, x, y, yaw, m["base"], K[p.kind]))
        # without mark_built, plan_build refuses a brick going on top of one it has not moved itself
        top = [p for p in bp.placements if p.level > 0]
        if top and bp.surface == "sheet":
            i = top[0].index
            done = [BP.Brick(b.id, b.kind, b.colour, b.x, b.y, b.yaw, b.base, b.k)          # not fixed
                    for b in built if b.id in [picks[j] for j in range(i)]]
            with pytest.raises(BP.BrickPlanError):
                BP.plan_build(world([b for b in inv if b.id not in {d.id for d in done}], done),
                              S.to_spec_step(bp, i, picks))


def test_height_limit_refused():
    inv = stock([("D7", "tan", 8)])
    bp = S.design(G.parse("build a tower 8 high"), inv, KINDS, LIMITS)          # 8 x 76.8 = 614 mm
    assert any("too tall" in p and "500" in p for p in bp.problems), bp.problems
    with pytest.raises(BP.BrickPlanError):                                     # brickplan agrees
        BP.plan_build(world(inv), S.to_spec(bp))
    low = dict(LIMITS, h_max=150.0)                                            # the old R[13] 0..150
    bp = S.design(G.parse("make a tower four high"), stock(HACK), KINDS, low)
    assert any("too tall" in p for p in bp.problems)
    g = S.shrink(G.parse("make a tower four high"), stock(HACK), KINDS, low)
    assert (g.shape, g.height) == ("tower", 2) and g.extras["shrunk_from"] == "tower 1x4"
    bp = S.design(g, stock(HACK), KINDS, low)
    assert not bp.problems and [p.kind for p in bp.placements] == ["D2", "D2"]   # short bricks keep it under 150
    assert any("short bricks first" in n for n in bp.notes)


def test_inventory_shortage_messages_and_shrink():
    bp, inv = design("build a house")
    assert "needs 11 D2, 2 seen" in bp.problems, bp.problems
    assert any(p.startswith("needs 11 bricks in all; 4 usable seen") for p in bp.problems)
    assert len(bp.placements) == 11                                              # the full design is still there
    check_studs(bp)
    g = S.shrink(G.parse("build a house"), inv, KINDS, LIMITS)
    assert g is not None and g.shape == "wall" and g.extras["instead_of"] == "house"
    assert (g.length, g.height) == (4, 1)
    bp, inv = design("build a wall 4 long two courses high")
    assert any("needs 7" in p for p in bp.problems)
    g = S.shrink(G.parse("build a wall 4 long two courses high"), inv, KINDS, LIMITS)
    assert (g.shape, g.length, g.height) == ("wall", 4, 1)
    g = S.shrink(G.parse("make a tower 6 high"), inv, KINDS, LIMITS)
    assert (g.shape, g.height) == ("tower", 4)
    bp, _ = design("build a house with a roof", [("D2", "yellow", 11), ("D4", "tan", 1)])
    assert "needs 4 D4, 1 seen" in bp.problems
    assert S.explain(bp).startswith("I can't build the house")
    assert S.explain(design("build an arch")[0]) == "The arch 1 takes 3 bricks (2 tan D7, 1 yellow D2)."


def test_outside_the_box_and_bricks_in_the_way():
    bp, _ = design("make a tower four high", origin=(300.0, 400.0, 0.0))
    assert any("outside the TOUCH2 box" in p for p in bp.problems)
    inv = stock(HACK) + [seen("yellow_D2_9", "D2", "yellow", PR21[0] + 70, PR21[1])]
    bp = S.design(G.parse("build an arch"), inv, KINDS, LIMITS)
    assert not bp.problems and any("yellow_D2_9 is where brick" in n and "move it off" in n for n in bp.notes)
    inv = stock(HACK) + [SeenBrick("tan_D7_end_1", "D7_end", "tan", -400.0, 600.0, 0.0, 128.0)]
    bp = S.design(G.parse("make a tower four high"), inv, KINDS, LIMITS)
    assert any("standing on its end" in n for n in bp.notes) and not bp.problems


def test_round_arch_part_used_when_there():
    inv = stock([("D7", "tan", 2), ("D3", "tan", 1)])
    bp = S.design(G.parse("build an arch"), inv, KINDS, LIMITS)
    assert not bp.problems and [p.kind for p in bp.placements] == ["D7", "D7", "D3"]
    assert [p.u for p in bp.placements] == [-128.0, 128.0, 0.0]
    check_studs(bp)
    plan_whole(bp, inv)


def test_add_an_arch_on_existing_pillars_and_beside_a_wall():
    ox, oy = -200.0, 470.0
    pillars = [seen("tan_D7_1", "D7", "tan", ox - 96, oy), seen("tan_D7_2", "D7", "tan", ox + 96, oy)]
    inv = pillars + stock([("D2", "yellow", 2)])
    bp = S.design(G.parse("add an arch"), inv, KINDS, LIMITS)
    assert not bp.problems and len(bp.placements) == 1, bp
    p = bp.placements[0]
    assert (p.kind, p.u, p.v, p.base) == ("D2", 0.0, 0.0, 76.8) and "already pillars" in " ".join(bp.notes)
    assert S.to_spec(bp)["built"] == ["tan_D7_1", "tan_D7_2"]
    plan = plan_whole(bp, inv)
    assert sorted(plan["bricks"]["moves"][0]["on"]) == ["tan_D7_1", "tan_D7_2"]
    # a wall already built at the centre: the new arch goes beside it, and the wall's bricks are not used
    wall = [seen(f"yellow_D2_w{i}", "D2", "yellow", PR21[0] + (i - 0.5) * 130.0, PR21[1]) for i in range(2)]
    inv = wall + stock([("D7", "tan", 2), ("D2", "yellow", 3)])
    bp = S.design(G.parse("add an arch"), inv, KINDS, LIMITS)
    assert not bp.problems and any("beside" in n for n in bp.notes), bp
    assert S.to_spec(bp)["built"] == ["yellow_D2_w0", "yellow_D2_w1"]
    assert all(not S.pick_of(p) for p in bp.placements)
    plan = plan_whole(bp, inv)
    assert not {m["brick"] for m in plan["bricks"]["moves"]} & {"yellow_D2_w0", "yellow_D2_w1"}


def test_baseplate_grid_from_the_cameras():
    grid = Grid(x=-150.0, y=430.0, yaw=90.0, surface=9.6, source="baseplate")
    bp, inv = design("build a tower 3 high on the baseplate", grid=grid)
    assert bp.surface == "baseplate" and bp.origin == (-150.0, 430.0, 90.0)
    assert bp.placements[0].base == 9.6
    check_studs(bp)
    plan_whole(bp, inv)
    bp, _ = design("build a tower 3 high", grid=grid)
    assert bp.surface == "sheet" and any("on the baseplate" in n for n in bp.notes)


def test_figure_rotate_move_unstack():
    inv = [seen("white_E1_1", "E1", "white", -460, 170), seen("white_E2_1", "E2", "white", -300, 170),
           seen("white_E3_1", "E3", "white", -140, 170)]
    bp = S.design(G.parse("build the robot"), inv, KINDS, LIMITS)
    assert not bp.problems and [p.kind for p in bp.placements] == ["E1", "E2", "E3"]
    assert any("front from its back" in n for n in bp.notes)
    check_studs(bp)
    plan_whole(bp, inv)
    assert any("needs 1 E3" in p for p in S.design(G.parse("build the robot"), inv[:2], KINDS, LIMITS).problems)

    inv = stock(HACK)
    bp = S.design(G.parse("rotate the yellow brick 90 degrees"), inv, KINDS, LIMITS)
    assert not bp.problems and len(bp.placements) == 1
    spec = S.to_spec(bp)
    assert spec["op"] == "rotate" and spec["deg"] == 90.0 and spec["placements"][0]["pick"] == spec["brick"]
    assert any("plan_rotate" in n for n in bp.notes) and any("2 that match" in n for n in bp.notes)
    m = BP.plan_build(world(inv), spec)["bricks"]["moves"][0]
    b = next(x for x in inv if x.id == spec["brick"])
    assert m["from"][:2] == m["to"][:2] and abs(BP.wrap(m["to"][2] - b.yaw - 90.0, 180.0)) < 0.1

    inv = [seen("tan_D7_1", "D7", "tan", -300.0, 330.0), seen("yellow_D2_1", "D2", "yellow", -150.0, 620.0)]
    bp = S.design(G.parse("move the khaki brick to the left"), inv, KINDS, LIMITS)
    assert not bp.problems
    spec = S.to_spec(bp)
    m = BP.plan_build(world(inv), spec)["bricks"]["moves"][0]
    assert abs(math.hypot(m["to"][0] - m["from"][0], m["to"][1] - m["from"][1]) - 100.0) < 0.2
    assert m["to"][0] > m["from"][0]                       # left as seen across the sheet = robot +X (5 Dec fit)
    bp = S.design(G.parse("move the khaki brick 50 mm towards the robot"), inv, KINDS, LIMITS)
    m = BP.plan_build(world(inv), S.to_spec(bp))["bricks"]["moves"][0]
    assert math.hypot(*m["to"][:2]) < math.hypot(*m["from"][:2]) - 49.0
    assert "I can't see a red" in S.design(G.parse("rotate the red brick"), inv, KINDS, LIMITS).problems[0]

    # a tower of three, then "knock it down": top first, each to a free spot on the sheet
    tb, tinv = design("build a tower 3 high")
    after = BP.plan_build(world(tinv), S.to_spec(tb))["bricks"]["after"]
    now = [SeenBrick(a["id"], next(b.kind for b in tinv if b.id == a["id"]), a["colour"], a["x"], a["y"], a["yaw"],
                     a["top"]) for a in after]
    bp = S.design(G.parse("knock it down"), now, KINDS, LIMITS)
    assert not bp.problems and len(bp.placements) == 2
    tops = {b.id: b.top for b in now}
    assert tops[S.pick_of(bp.placements[0])] > tops[S.pick_of(bp.placements[1])]
    plan = BP.plan_build(world(now), S.to_spec(bp))
    assert all(m["base"] == 0.0 for m in plan["bricks"]["moves"])
    assert "nothing is stacked" in S.design(G.parse("take it apart"), inv, KINDS, LIMITS).problems[0]


# ----------------------------------------------------------------------------- voice
def test_listen_falls_back_to_typing(monkeypatch):
    said = []
    monkeypatch.setitem(sys.modules, "sounddevice", None)                    # no microphone library
    text = V.listen(1, out=said.append, ask=lambda prompt: "build a wall 4 bricks long")
    assert text == "build a wall 4 bricks long"
    assert any("can't listen" in s for s in said)
    assert V.listen(typed_only=True, out=said.append, ask=lambda p: "  stack them ") == "stack them"

    def eof(prompt):
        raise EOFError
    assert V.listen(typed_only=True, ask=eof) == ""


def test_listen_uses_the_kit_speech_code(monkeypatch):
    import numpy as np
    from agent import speech
    monkeypatch.setattr(speech, "available", lambda: {"usable": ["fake"]})
    monkeypatch.setattr(V, "_record", lambda seconds, device, out: np.zeros(16000, np.float32))
    monkeypatch.setattr(speech, "transcribe_pcm", lambda pcm, **kw: "robot, build a tower four high")
    said = []
    assert V.listen(1, out=said.append, ask=lambda p: "typed") == "build a tower four high"


def test_say_prints_and_uses_windows_voice():
    out = []
    assert V.say("Building a wall.", platform="linux", out=out.append) is False and out == ["Robot: Building a wall."]
    ran = []

    class P:
        returncode, stderr = 0, b""

    def run(cmd, input=None, **kw):
        ran.append((cmd, input))
        return P()
    ok = V.say("Building a wall 4 bricks long.", platform="win32", out=out.append, run=run,
               which=lambda n: "C:\\Windows\\powershell.exe" if n.startswith("powershell") else None)
    assert ok is True and "System.Speech" in " ".join(ran[0][0]) and b"Building a wall" in ran[0][1]
    assert "Building a wall 4 bricks long." not in " ".join(ran[0][0])     # text goes on stdin, not the command
