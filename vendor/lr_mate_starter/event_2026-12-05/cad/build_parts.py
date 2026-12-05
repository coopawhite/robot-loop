#!/usr/bin/env python3
"""
build_parts.py - regenerate the robot pick-and-place brick family for simulation.

Rebuilds, in CadQuery, the parts that were designed in Autodesk Fusion on 3 Dec 2026
(Fusion scripts in the claude.ai chat "Ejector vacuum pump setup"). The original
.3mf exports live on a PC we cannot reach, so every part here is re-derived from the
Fusion script source: same sketches, same extrudes, same fillets/chamfers, same order.

Frame convention for EVERY part (same as the Fusion components):
    origin = centre of the bottom face (bounding-box centre in X/Y, z = 0 on the table)
    +Z up, length along X, width along Y, units = millimetres in CAD/mesh files.
    URDF / USD files are in metres and kilograms (meshes scaled by 0.001).
    "Front" of the E robot parts is the -Y face (y = -32).

Run (Python 3.12 venv with cadquery, trimesh, scipy, shapely, manifold3d, usd-core):
    /home/claude/venv312/bin/python build_parts.py            # everything
    /home/claude/venv312/bin/python build_parts.py D2 D7      # just some parts

Outputs (relative to this file):
    parts/<NAME>/<NAME>.step|.stl|.obj      exact CAD + meshes (mm)
    parts/<NAME>/<NAME>_collision.json      collision primitives (mm)
    parts/<NAME>/collision/<NAME>_cNN.obj   one convex hull OBJ per collision piece (mm)
    parts/<NAME>/<NAME>.urdf                single-link URDF (metres, kg)
    parts/<NAME>/<NAME>.usda                USD with UsdPhysics rigid body/mass/collision (metres, kg)
    parts.json                              dims, studs, sockets, pick faces, mass, inertia, friction, colours
"""
import json
import math
import os
import sys

import numpy as np
import cadquery as cq
import trimesh
import shapely
from scipy import ndimage
from scipy.spatial import ConvexHull, HalfspaceIntersection
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "parts")

# --------------------------------------------------------------------------------------
# Design parameters (verbatim from the Fusion scripts, 3 Dec 2026)
# --------------------------------------------------------------------------------------
PITCH = 32.0                    # stud spacing: LEGO 8 mm x 4
H = 1.2 * PITCH                 # one brick course: 38.4 mm
STUD_R = 0.3 * PITCH            # stud root radius 9.6 (19.2 dia)
STUD_H = 6.8                    # stud height
TAPER = 12.0                    # stud and socket taper, degrees (narrower going up)
R_TOP = STUD_R - STUD_H * math.tan(math.radians(TAPER))   # 8.155 stud top radius
STUD_TOP_FILLET = 1.0           # 'stud top rounding'
CLEAR = 0.3                     # socket radius = stud radius + 0.3
SOCK_R = STUD_R + CLEAR         # 9.9 socket mouth radius (before lead-in)
SOCK_D = STUD_H + 0.5           # 7.3 socket depth (0.5 mm air above the stud)
LEADIN = 2.0                    # 'socket lead-in' equal-distance chamfer at the mouth
CORNER = 2.0                    # 'corner fillets' on vertical edges
UNDER_FILLET = 1.0              # 'underside fillet' on the bottom face edges
TOP_CHAMFER = 0.8               # 'top edge chamfer' (user parameter face_chamfer)
CUP_R, ROOM = 21.0, 5.0         # 42 mm suction cup lip; studs only where cup keeps >= 5 mm room

# Typical-print assumptions for the mass estimate (state them; real parts must be weighed)
PLA_DENSITY = 1.24              # g/cm3
LINE_W, WALLS = 0.40, 3         # 0.4 nozzle, 3 perimeters -> 1.2 mm wall (as specified by Alastair, 5 Dec)
LAYER_H, TB_LAYERS = 0.20, 5    # 5 top/bottom layers -> 1.0 mm skin
INFILL = 0.10                   # 10 % infill (as specified by Alastair, 5 Dec)
VOXEL = 0.5                     # mm voxel pitch for the shell/infill model

# Friction suggestions (not measured: typical published ranges for FDM PLA)
FRICTION = {
    "PLA_on_PLA": {"static": 0.45, "dynamic": 0.35, "range": "0.35-0.5 static, 0.3-0.4 dynamic; printed layer lines raise it along the layers"},
    "PLA_on_aluminium": {"static": 0.35, "dynamic": 0.28, "range": "0.25-0.4 (dry, machined/anodised plate)"},
    "PLA_on_paper": {"static": 0.45, "dynamic": 0.38, "range": "0.35-0.55 (A3 sheet on the table)"},
    "restitution": 0.1,
    "note": "Suggested starting values only. Measure with a tilt test (tan of slip angle) on the real table, plate and sheet.",
}


def hsv_cv_to_srgb(h, s, v):
    """OpenCV HSV (H 0-180, S/V 0-255) -> sRGB 0-255."""
    import colorsys
    r, g, b = colorsys.hsv_to_rgb(h / 180.0, s / 255.0, v / 255.0)
    return [int(round(r * 255)), int(round(g * 255)), int(round(b * 255))]


# Appearance observed by camera A at the hackathon (5 Dec 2026). Values are camera-space
# (auto white balance, workshop lighting), not calibrated albedo.
APPEARANCE = {
    "tan_PLA": {
        "camera_A_hsv_opencv": {"H": [17, 18], "S": [134, 158], "V": [138, 160]},
        "camera_A_srgb_from_hsv_centre": hsv_cv_to_srgb(17.5, 146, 149),
        "srgb_approx_reported": [160, 126, 78],
        "suggested_albedo_srgb": [160, 126, 78],
        "observed_on": "top face of D2-style 2x4 bricks",
    },
    "white_PLA": {
        "camera_A_hsv_opencv": {"H": 19, "S": 66, "V": 253},
        "camera_A_srgb_from_hsv": hsv_cv_to_srgb(19, 66, 253),
        "suggested_albedo_srgb": [235, 233, 226],
        "observed_on": "top face of D2-style 2x4 bricks (warm cast is the camera white balance)",
    },
    "green_PLA": {"suggested_albedo_srgb": [40, 150, 70], "observed_on": "60 mm cubes", "note": "not measured, nominal"},
    "orange_PLA": {"suggested_albedo_srgb": [235, 110, 30], "observed_on": "60 mm cubes", "note": "not measured, nominal"},
    "A3_paper_sheet": {"camera_A_hsv_opencv": {"H": 20, "S": 50, "V": 254}, "camera_A_srgb_from_hsv": hsv_cv_to_srgb(20, 50, 254)},
    "aluminium_plate": {"camera_A_hsv_opencv": {"H": 16, "S": 119, "V": 123}, "camera_A_srgb_from_hsv": hsv_cv_to_srgb(16, 119, 123)},
}


# --------------------------------------------------------------------------------------
# Geometry helpers (each mirrors a helper in the Fusion scripts)
# --------------------------------------------------------------------------------------
def grid(nx, ny):
    """Fusion grid(): stud/socket centres for an nx x ny part, centred on the origin."""
    return [((i - (nx - 1) / 2.0) * PITCH, (j - (ny - 1) / 2.0) * PITCH) for i in range(nx) for j in range(ny)]


def pick_studs(g, pickable=True):
    """Fusion rule: on a pickable part keep a stud only if the 42 mm cup keeps >= 5 mm room."""
    return [p for p in g if (not pickable) or math.hypot(*p) - STUD_R >= CUP_R + ROOM]


def block(L, W, h, corner=CORNER, underside=True):
    """Fusion block()/make() body: box, vertical corner fillets, underside fillet, top chamfer."""
    s = cq.Workplane("XY").box(L, W, h, centered=(True, True, False)).val()
    s = s.fillet(corner, [e for e in s.Edges() if _is_vertical(e)])
    if underside:
        s = s.fillet(UNDER_FILLET, [e for e in s.Edges() if _on_z(e, 0.0)])
    s = s.chamfer(TOP_CHAMFER, None, [e for e in s.Edges() if _on_z(e, h)])
    return s


def _is_vertical(e):
    a, b = e.startPoint(), e.endPoint()
    return abs(a.x - b.x) < 1e-6 and abs(a.y - b.y) < 1e-6 and abs(a.z - b.z) > 1e-6


def _on_z(e, z, tol=1e-5):
    bb = e.BoundingBox()
    return abs(bb.zmin - z) < tol and abs(bb.zmax - z) < tol


def add_studs(s, pos, h):
    """Fusion add_studs(): 12 deg tapered boss, 6.8 tall, 1 mm rounding on the top edge."""
    for x, y in pos:
        st = cq.Solid.makeCone(STUD_R, R_TOP, STUD_H, pnt=cq.Vector(x, y, h))
        st = st.fillet(STUD_TOP_FILLET, [e for e in st.Edges() if _on_z(e, h + STUD_H)])
        s = s.fuse(st)
    return s.clean()


def socket_cutter(x, y):
    """Revolved cutter = Fusion 'sockets' tapered cut (r 9.9 at mouth, 12 deg, 7.3 deep)
    plus the 2 mm equal-distance 'socket lead-in' chamfer (2 mm along the bottom face,
    2 mm along the conical wall). Extended 1 mm below z=0 so the cut is clean."""
    t = math.tan(math.radians(TAPER))
    a = (SOCK_R + LEADIN, 0.0)                                                   # on the bottom face
    b = (SOCK_R - LEADIN * math.sin(math.radians(TAPER)), LEADIN * math.cos(math.radians(TAPER)))  # on the wall
    slope = (a[0] - b[0]) / (b[1] - a[1])
    r_bot = a[0] + slope * 1.0
    top_r = SOCK_R - SOCK_D * t
    pts = [(0, -1.0), (r_bot, -1.0), b, (top_r, SOCK_D), (0, SOCK_D)]
    prof = cq.Workplane("XZ").polyline(pts).close()
    cut = prof.revolve(360, (0, 0, 0), (0, 1, 0)).val()
    return cut.translate(cq.Vector(x, y, 0))


def add_sockets(s, pos):
    for x, y in pos:
        s = s.cut(socket_cutter(x, y))
    return s.clean()


def xz_prism(loop, y0, y1):
    """Polygon drawn in the X-Z plane, extruded along Y from y0 to y1 (Fusion xz_cut)."""
    wp = cq.Workplane("XZ", origin=(0, y1, 0)).polyline(loop).close()
    # Workplane 'XZ' normal is -Y, so extrude positive distance goes from y1 towards y0
    return wp.extrude(y1 - y0).val()


def xz_circle(x, z, r, y0, y1):
    return cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0))


# --------------------------------------------------------------------------------------
# Part builders. Each returns (solid, meta) where meta drives parts.json & collision.
# --------------------------------------------------------------------------------------
def make_brick(name, nx, ny, height, pickable=True, sockets=True):
    """Fusion make(): the D-family brick."""
    L, W = nx * PITCH, ny * PITCH
    s = block(L, W, height)
    g = grid(nx, ny)
    studs = pick_studs(g, pickable)
    if studs:
        s = add_studs(s, studs, height)
    socks = g if sockets else []
    if socks:
        s = add_sockets(s, socks)
    meta = dict(L=L, W=W, h=height, studs=studs, sockets=socks, pickable=pickable, corner=CORNER)
    return s, meta


def make_cube():
    """A cube 60: 60 mm cube, all 12 edges rounded 2 mm (final 'symmetrical' version)."""
    s = cq.Workplane("XY").box(60, 60, 60, centered=(True, True, False)).val()
    s = s.fillet(2.0, s.Edges())
    return s, dict(L=60, W=60, h=60, studs=[], sockets=[], pickable=True, corner=2.0)


def make_pyramid():
    """B regular pyramid: regular tetrahedron, 135 mm edge, all six edges rounded 4 mm."""
    S = 135.0
    r_out = S / math.sqrt(3)
    hh = S * math.sqrt(2.0 / 3.0)
    base = [cq.Vector(r_out * math.cos(math.radians(a)), r_out * math.sin(math.radians(a)), 0) for a in (90, 210, 330)]
    apex = cq.Vector(0, 0, hh)
    faces = [cq.Face.makeFromWires(cq.Wire.makePolygon([base[0], base[2], base[1]], close=True))]
    for i in range(3):
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon([base[i], base[(i + 1) % 3], apex], close=True)))
    sol = cq.Solid.makeSolid(cq.Shell.makeShell(faces)).fix()
    sol = sol.fillet(4.0, sol.Edges())
    bb = sol.BoundingBox()
    return sol, dict(L=bb.xlen, W=bb.ylen, h=bb.zmax, studs=[], sockets=[], pickable=True, corner=4.0,
                     tet=dict(edge=S, r_out=r_out, height_sharp=hh))


def make_tower():
    """C tower block: revolved section (cone socket underneath, cone top), shoulder fillet 2 mm."""
    prof = [(0, 9), (30.3, 9), (39.3, 0), (41, 0), (42, 1), (42, 19), (31.8, 29.2), (31, 30), (0, 30)]
    sol = cq.Workplane("XZ").polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0)).val()
    sh = [e for e in sol.Edges() if _on_z(e, 19.0, 1e-4)]
    sol = sol.fillet(2.0, sh)
    return sol, dict(L=84, W=84, h=30, studs=[], sockets=[], pickable=True, corner=0.0, profile=prof)


def make_arch():
    """D3 round arch 2x6: 192 x 64 x 76.8, half-circle opening R64, 8 studs, 4 sockets (feet)."""
    HT, L, W, R = 2 * H, 6 * PITCH, 2 * PITCH, 2 * PITCH
    s = cq.Workplane("XY").box(L, W, HT, centered=(True, True, False)).val()
    s = s.fillet(CORNER, [e for e in s.Edges() if _is_vertical(e)])
    s = s.chamfer(TOP_CHAMFER, None, [e for e in s.Edges() if _on_z(e, HT)])
    # (the Fusion script gathered the foot underside edges but never filleted them: no underside fillet)
    cyl = cq.Solid.makeCylinder(R, 200, cq.Vector(0, -100, 0), cq.Vector(0, 1, 0))
    s = s.cut(cyl).clean()
    arcs = [e for e in s.Edges() if e.geomType() == "CIRCLE" and abs(e.radius() - R) < 0.01]
    s = s.chamfer(2.0, None, arcs)
    studs = [(x * PITCH, y * PITCH) for x in (-2.5, -1.5, 1.5, 2.5) for y in (-0.5, 0.5)]
    feet = [(x * PITCH, y * PITCH) for x in (-2.5, 2.5) for y in (-0.5, 0.5)]
    s = add_studs(s, studs, HT)
    s = add_sockets(s, feet)
    return s, dict(L=L, W=W, h=HT, studs=studs, sockets=feet, pickable=True, corner=CORNER, arch_R=R)


def make_tall():
    """D7 tall brick 2x4: two courses tall (76.8), 4 end studs, 8 sockets."""
    return make_brick("D7", 4, 2, 2 * H)


END4 = [(x * PITCH, y * PITCH) for x in (-1.5, 1.5) for y in (-0.5, 0.5)]
ALL8 = [(x * PITCH, y * PITCH) for x in (-1.5, -0.5, 0.5, 1.5) for y in (-0.5, 0.5)]
LEG_GAP = [(-14, 0), (14, 0), (14, 14), (0, 28), (-14, 14)]


def make_legs():
    """E1 robot legs: 2x4 block, pointed gap between the legs cut right through (front to back)."""
    L, W = 4 * PITCH, 2 * PITCH
    s = block(L, W, H)
    s = s.cut(xz_prism(LEG_GAP, -100, 100)).clean()
    s = add_sockets(s, END4)
    s = add_studs(s, END4, H)
    return s, dict(L=L, W=W, h=H, studs=END4, sockets=END4, pickable=True, corner=CORNER)


def make_body():
    """E2 robot body: 2x4 block + arms (x 63..78, y +-18, 30 tall, 8 mm shoulder chamfer),
    1.5 mm deep chest panel in the front (-Y) face, 8 sockets, 4 end studs."""
    L, W = 4 * PITCH, 2 * PITCH
    s = block(L, W, H)
    for sgn in (-1, 1):
        x0, x1 = sorted((sgn * 63, sgn * 78))
        arm = cq.Workplane("XY").box(x1 - x0, 36, 30, centered=False).val().translate(cq.Vector(x0, -18, 0))
        s = s.fuse(arm)
    s = s.clean()
    top_out = [e for e in s.Edges() if e.geomType() == "LINE" and _on_z(e, 30.0) and
               abs(abs(e.startPoint().x) - 78) < 1e-5 and abs(abs(e.endPoint().x) - 78) < 1e-5]
    s = s.chamfer(8.0, None, top_out)
    panel = cq.Workplane("XY").box(52, 1.5 + 1.0, 18, centered=False).val().translate(cq.Vector(-26, -32 - 1.0, 11))
    s = s.cut(panel).clean()
    s = add_sockets(s, ALL8)
    s = add_studs(s, END4, H)
    return s, dict(L=156, W=W, h=H, studs=END4, sockets=ALL8, pickable=True, corner=CORNER)


def make_head():
    """E3 robot head: 2x4 block with 10 mm corners, eyes (r 9 at x +-24, z 23) and mouth slot
    (x -20..20, z 7..12) sunk 2 mm into the front (-Y) face, 8 sockets, smooth top."""
    L, W = 4 * PITCH, 2 * PITCH
    s = block(L, W, H, corner=10.0)
    for x in (-24, 24):
        s = s.cut(xz_circle(x, 23, 9, -33, -30))
    mouth = cq.Workplane("XY").box(40, 3.0, 5, centered=False).val().translate(cq.Vector(-20, -33, 7))
    s = s.cut(mouth).clean()
    s = add_sockets(s, ALL8)
    return s, dict(L=L, W=W, h=H, studs=[], sockets=ALL8, pickable=True, corner=10.0)


PARTS = {
    "A_cube_60":           dict(fn=make_cube, fusion_cm3=None, colour="green_PLA", alt_colours=["orange_PLA"], priority=1),
    "B_regular_pyramid":   dict(fn=make_pyramid, fusion_cm3=None, colour="orange_PLA", priority=3),
    "C_tower_block":       dict(fn=make_tower, fusion_cm3=117.1, colour="orange_PLA", priority=3),
    "D1_brick_2x3":        dict(fn=lambda: make_brick("D1", 3, 2, H), fusion_cm3=None, colour="tan_PLA", priority=2),
    "D2_brick_2x4":        dict(fn=lambda: make_brick("D2", 4, 2, H), fusion_cm3=305.0, colour="tan_PLA", alt_colours=["white_PLA"], priority=1),
    "D3_round_arch_2x6":   dict(fn=make_arch, fusion_cm3=536.0, colour="tan_PLA", priority=2),
    "D4_cap_2x2":          dict(fn=lambda: make_brick("D4", 2, 2, H), fusion_cm3=None, colour="tan_PLA", priority=2),
    "D5_baseplate_6x4":    dict(fn=lambda: make_brick("D5", 6, 4, 0.3 * PITCH, pickable=False, sockets=False), fusion_cm3=276.0, colour="white_PLA", priority=1),
    "D7_tall_brick_2x4":   dict(fn=make_tall, fusion_cm3=620.0, colour="tan_PLA", alt_colours=["white_PLA"], priority=1),
    "E1_robot_legs":       dict(fn=make_legs, fusion_cm3=None, colour="white_PLA", priority=2),
    "E2_robot_body":       dict(fn=make_body, fusion_cm3=None, colour="white_PLA", priority=2),
    "E3_robot_head":       dict(fn=make_head, fusion_cm3=None, colour="white_PLA", priority=2),
}


# --------------------------------------------------------------------------------------
# Collision model: convex pieces. Bricks use a socket-aware decomposition so that stacked
# parts do not interpenetrate: an upper body box above the 7.3 mm socket layer, the socket
# layer split into convex blocks around SQUARE holes (half-side 9.9 = socket mouth radius)
# with the 2 mm x 45 deg lead-in kept as a chamfer, and studs as cylinders / frustum hulls.
# --------------------------------------------------------------------------------------
def _hs_piece(bounds, extra=()):
    """Convex piece = box bounds [(x0,x1),(y0,y1),(z0,z1)] intersected with extra half-spaces
    given as (a,b,c,d) meaning a*x+b*y+c*z+d <= 0. Returns hull vertices."""
    (x0, x1), (y0, y1), (z0, z1) = bounds
    hs = [(-1, 0, 0, x0), (1, 0, 0, -x1), (0, -1, 0, y0), (0, 1, 0, -y1), (0, 0, -1, z0), (0, 0, 1, -z1)]
    hs += list(extra)
    hs = np.array(hs, float)
    c = np.array([(x0 + x1) / 2, (y0 + y1) / 2, z0 + 0.75 * (z1 - z0)])
    if extra and np.any(hs[:, :3] @ c + hs[:, 3] >= 0):
        c = np.array([(x0 + x1) / 2, (y0 + y1) / 2, z1 - 1e-3 * (z1 - z0)])
    v = HalfspaceIntersection(hs, c).intersections
    return v[ConvexHull(v).vertices]


def _box(name, x0, x1, y0, y1, z0, z1):
    return dict(name=name, type="box", center=[(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2],
                size=[x1 - x0, y1 - y0, z1 - z0])


def _convex(name, verts):
    v = np.asarray(verts, float)
    v = v[ConvexHull(v).vertices]
    return dict(name=name, type="convex", vertices=np.round(v, 4).tolist())


def socket_layer(region, holes, zt=SOCK_D, c=LEADIN, tag="slab"):
    """Decompose the socket layer (z 0..zt) of an axis-aligned region into convex pieces,
    leaving a square hole of half-side SOCK_R at every socket centre, with a c x c
    45 deg lead-in chamfer on the bottom edges that face a hole."""
    (x0, x1), (y0, y1) = region
    a = SOCK_R
    hs = [h for h in holes if x0 < h[0] < x1 and y0 < h[1] < y1]
    rows = sorted(set(round(h[1], 6) for h in hs))
    pieces = []
    if not hs:
        return [_box(f"{tag}_full", x0, x1, y0, y1, 0, zt)]
    # y bands between hole rows (full length strips)
    ybreaks = [y0] + [v for r in rows for v in (r - a, r + a)] + [y1]
    k = 0
    for i in range(0, len(ybreaks) - 1, 2):
        ya, yb = ybreaks[i], ybreaks[i + 1]
        if yb - ya < 1e-6:
            continue
        extra = []
        if i > 0:                      # hole row below this strip (towards -y): chamfer at y = ya
            extra.append((0, -1, -1, ya + c))      # (y - ya) + z >= c
        if i + 1 < len(ybreaks) - 1:   # hole row above (towards +y): chamfer at y = yb
            extra.append((0, 1, -1, -yb + c))      # (yb - y) + z >= c
        v = _hs_piece([(x0, x1), (ya, yb), (0, zt)], extra)
        pieces.append(_convex(f"{tag}_strip{k}", v)); k += 1
    # x gaps inside each hole row
    for r in rows:
        xs = sorted(h[0] for h in hs if abs(h[1] - r) < 1e-6)
        xb = [x0] + [v for x in xs for v in (x - a, x + a)] + [x1]
        for i in range(0, len(xb) - 1, 2):
            xa_, xb_ = xb[i], xb[i + 1]
            if xb_ - xa_ < 1e-6:
                continue
            extra = []
            if i > 0:
                extra.append((-1, 0, -1, xa_ + c))
            if i + 1 < len(xb) - 1:
                extra.append((1, 0, -1, -xb_ + c))
            v = _hs_piece([(xa_, xb_), (r - a, r + a), (0, zt)], extra)
            pieces.append(_convex(f"{tag}_row{rows.index(r)}_gap{i // 2}", v))
    return pieces


def stud_pieces(studs, h, seg=24):
    out = []
    for i, (x, y) in enumerate(studs):
        ang = np.linspace(0, 2 * np.pi, seg, endpoint=False)
        bot = np.c_[x + STUD_R * np.cos(ang), y + STUD_R * np.sin(ang), np.full(seg, h)]
        top = np.c_[x + R_TOP * np.cos(ang), y + R_TOP * np.sin(ang), np.full(seg, h + STUD_H)]
        p = _convex(f"stud{i}", np.vstack([bot, top]))
        p["primitive_equivalent"] = dict(type="cylinder", center=[x, y, h + STUD_H / 2], radius=STUD_R,
                                         length=STUD_H, axis="z",
                                         note="cylinder at root radius (conservative); hull is the true 12 deg frustum")
        out.append(p)
    return out


def collision_model(name, meta, mesh):
    L, W, h = meta["L"], meta["W"], meta["h"]
    st, so = meta["studs"], meta["sockets"]
    zt = SOCK_D if so else 0.0
    P = []
    if name.startswith("D") and name != "D3_round_arch_2x6" or name == "E3_robot_head":
        if zt > 0:
            P += socket_layer(((-L / 2, L / 2), (-W / 2, W / 2)), so)
        if name == "E3_robot_head":     # 10 mm corners: rounded-rectangle hull above the socket layer
            P.append(_convex("body", _rounded_rect_prism(L, W, 10.0, zt, h)))
        else:
            P.append(_box("body", -L / 2, L / 2, -W / 2, W / 2, zt, h))
    elif name == "D3_round_arch_2x6":
        R = meta["arch_R"]
        for sgn, tag in ((-1, "footL"), (1, "footR")):
            xa, xb = sorted((sgn * R, sgn * L / 2))
            P += socket_layer(((xa, xb), (-W / 2, W / 2)), so, tag=tag)
            P.append(_box(f"{tag}_upper", xa, xb, -W / 2, W / 2, zt, h))
        n = 16                           # strips over the half circle (chord sag 0.31 mm into the opening)
        th = np.linspace(np.pi, 0, n + 1)
        for i in range(n):
            xa, xb = R * np.cos(th[i]), R * np.cos(th[i + 1])
            za, zb = R * np.sin(th[i]), R * np.sin(th[i + 1])
            v = [(xa, y, za) for y in (-W / 2, W / 2)] + [(xb, y, zb) for y in (-W / 2, W / 2)] + \
                [(x, y, h) for x in (xa, xb) for y in (-W / 2, W / 2)]
            P.append(_convex(f"arch_strip{i}", v))
    elif name == "E1_robot_legs":
        for sgn, tag in ((-1, "legL"), (1, "legR")):
            xa, xb = sorted((sgn * 14, sgn * L / 2))
            P += socket_layer(((xa, xb), (-W / 2, W / 2)), so, tag=tag)
            P.append(_box(f"{tag}_upper", xa, xb, -W / 2, W / 2, zt, h))
        for sgn, tag in ((-1, "crotchL"), (1, "crotchR")):
            pts2 = [(sgn * 14, 14), (0, 28), (0, h), (sgn * 14, h)]
            P.append(_convex(tag, [(x, y, z) for x, z in pts2 for y in (-W / 2, W / 2)]))
    elif name == "E2_robot_body":
        P += socket_layer(((-64, 64), (-W / 2, W / 2)), so)
        P.append(_box("body", -64, 64, -W / 2, W / 2, zt, h))
        for sgn, tag in ((-1, "armL"), (1, "armR")):
            prof = [(63, 0), (78, 0), (78, 22), (70, 30), (63, 30)]
            P.append(_convex(tag, [(sgn * x, y, z) for x, z in prof for y in (-18, 18)]))
    elif name == "A_cube_60":
        P.append(_box("body", -30, 30, -30, 30, 0, 60))
    elif name == "B_regular_pyramid":
        P.append(_convex("hull", mesh.convex_hull.vertices))
    elif name == "C_tower_block":
        prof = meta["profile"]
        seg = 48
        ang = np.linspace(0, 2 * np.pi, seg, endpoint=False)
        upper = [(r * np.cos(a), r * np.sin(a), z) for r, z in prof if z >= 9 for a in ang]
        P.append(_convex("upper", upper))
        nsec = 24
        sa = np.linspace(0, 2 * np.pi, nsec + 1)
        for i in range(nsec):
            v = []
            for a in (sa[i], sa[i + 1]):
                for r, z in ((39.3, 0), (41, 0), (42, 1), (42, 9), (30.3, 9)):
                    v.append((r * np.cos(a), r * np.sin(a), z))
            P.append(_convex(f"ring{i}", v))
    if st:
        P += stud_pieces(st, h)
    return P


def _rounded_rect_prism(L, W, r, z0, z1, seg=8):
    pts = []
    for cx, cy, a0 in ((L / 2 - r, W / 2 - r, 0), (-L / 2 + r, W / 2 - r, 90), (-L / 2 + r, -W / 2 + r, 180), (L / 2 - r, -W / 2 + r, 270)):
        for a in np.linspace(a0, a0 + 90, seg + 1):
            pts.append((cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))))
    return [(x, y, z) for x, y in pts for z in (z0, z1)]


def piece_mesh(p):
    if p["type"] == "box":
        m = trimesh.creation.box(extents=p["size"])
        m.apply_translation(p["center"])
        return m
    return trimesh.Trimesh(p["vertices"]).convex_hull


# --------------------------------------------------------------------------------------
# Mass properties
# --------------------------------------------------------------------------------------
def voxel_print_model(mesh):
    """Shell + infill model of an FDM print on a VOXEL grid.
    A voxel is 'shell' if, in its own layer (z-slice), it is within WALLS*LINE_W of the
    outline (perimeters), or within TB_LAYERS*LAYER_H of an outside voxel straight above or
    below it (top/bottom skins). Everything else is infill at INFILL density."""
    lo, hi = mesh.bounds
    xs = np.arange(lo[0] + VOXEL / 2, hi[0], VOXEL)
    ys = np.arange(lo[1] + VOXEL / 2, hi[1], VOXEL)
    zs = np.arange(lo[2] + VOXEL / 2, hi[2], VOXEL)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    inside = np.zeros((len(xs), len(ys), len(zs)), bool)
    for k, z in enumerate(zs):
        sec = mesh.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        if sec is None:
            continue
        p2, _ = sec.to_2D(to_2D=np.eye(4)) if hasattr(sec, "to_2D") else sec.to_planar(to_2D=np.eye(4))
        polys = p2.polygons_full
        if not len(polys):
            continue
        geom = shapely.unary_union(list(polys))
        inside[:, :, k] = shapely.contains_xy(geom, X, Y)
    # Partial-volume weighting: an inside voxel at EDT distance d (to the nearest outside
    # voxel centre) spans depths [d - VOXEL, d] below the surface, so the fraction of it lying
    # within a skin of thickness T is clip((T - (d - VOXEL)) / VOXEL, 0, 1).
    Tw, Ts = WALLS * LINE_W, TB_LAYERS * LAYER_H
    wall = np.zeros(inside.shape, np.float32)
    for k in range(inside.shape[2]):
        if inside[:, :, k].any():
            d = ndimage.distance_transform_edt(np.pad(inside[:, :, k], 1), sampling=VOXEL)[1:-1, 1:-1]
            wall[:, :, k] = np.where(inside[:, :, k], np.clip((Tw - (d - VOXEL)) / VOXEL, 0, 1), 0)
    dz = ndimage.distance_transform_edt(np.pad(inside, ((0, 0), (0, 0), (1, 1))), sampling=(1e6, 1e6, VOXEL))[:, :, 1:-1]
    skin = np.where(inside, np.clip((Ts - (dz - VOXEL)) / VOXEL, 0, 1), 0).astype(np.float32)
    shell = np.maximum(wall, skin)
    w = np.where(inside, shell + (1 - shell) * INFILL, 0.0)
    pts = np.stack(np.meshgrid(xs, ys, zs, indexing="ij"), -1)
    return inside, shell, w, pts


def mass_props(mesh):
    V = mesh.volume                       # mm3
    solid_m = V * 1e-3 * PLA_DENSITY      # g
    com_s = mesh.center_mass
    I_s = mesh.moment_inertia * PLA_DENSITY * 1e-3   # g*mm2 about COM (trimesh uses density 1 per mm3)
    inside, shell, w, pts = voxel_print_model(mesh)
    nin = inside.sum()
    vox_scale = V / (nin * VOXEL ** 3)    # calibrate voxel volume to exact volume
    eff_frac = w.sum() / nin              # effective solid fraction
    shell_frac = shell[inside].sum() / nin
    m_typ = solid_m * eff_frac
    p = pts[inside]
    ww = w[inside]
    com_t = (p * ww[:, None]).sum(0) / ww.sum()
    d = p - com_t
    dm = ww * (m_typ / ww.sum())
    I_t = np.zeros((3, 3))
    r2 = (d ** 2).sum(1)
    for i in range(3):
        for j in range(3):
            I_t[i, j] = (dm * ((r2 if i == j else 0) - d[:, i] * d[:, j])).sum()
    I_t += np.eye(3) * m_typ * VOXEL ** 2 / 6.0   # voxel self-inertia (tiny)
    return dict(
        volume_cm3=V / 1000.0, voxel_volume_calibration=vox_scale,
        solid=dict(mass_g=solid_m, com_mm=com_s.tolist(), inertia_g_mm2=I_s.tolist()),
        typical=dict(mass_g=m_typ, solid_fraction=eff_frac, shell_fraction_of_volume=shell_frac,
                     com_mm=com_t.tolist(), inertia_g_mm2=I_t.tolist()),
    )


def to_si_inertia(I_g_mm2):
    return (np.asarray(I_g_mm2) * 1e-3 * 1e-6)   # g->kg, mm2->m2


# --------------------------------------------------------------------------------------
# Writers
# --------------------------------------------------------------------------------------
def write_urdf(name, d, pieces, colour_rgb, mp):
    m = mp["typical"]
    I = to_si_inertia(m["inertia_g_mm2"])
    com = np.array(m["com_mm"]) * 1e-3
    rgba = " ".join(f"{c / 255:.3f}" for c in colour_rgb) + " 1"
    col = []
    for i, p in enumerate(pieces):
        if p["type"] == "box":
            c = np.array(p["center"]) * 1e-3
            s = np.array(p["size"]) * 1e-3
            geo = f'<box size="{s[0]:.5f} {s[1]:.5f} {s[2]:.5f}"/>'
        else:
            c = np.zeros(3)
            geo = f'<mesh filename="collision/{name}_c{i:02d}.obj" scale="0.001 0.001 0.001"/>'
        col.append(f'    <collision name="{p["name"]}">\n      <origin xyz="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" rpy="0 0 0"/>\n'
                   f'      <geometry>{geo}</geometry>\n    </collision>')
    txt = f"""<?xml version="1.0"?>
<!-- {name}: generated by build_parts.py. Units m/kg. Frame: origin at centre of bottom face, +Z up, length along X.
     Inertial = typical print estimate (1.2 mm walls, 1.0 mm top/bottom skins, 10 % infill, PLA 1.24 g/cm3). Weigh the real part. -->
<robot name="{name}">
  <material name="{d['colour']}"><color rgba="{rgba}"/></material>
  <link name="{name}">
    <inertial>
      <origin xyz="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" rpy="0 0 0"/>
      <mass value="{m['mass_g'] / 1000:.5f}"/>
      <inertia ixx="{I[0, 0]:.4e}" ixy="{I[0, 1]:.4e}" ixz="{I[0, 2]:.4e}" iyy="{I[1, 1]:.4e}" iyz="{I[1, 2]:.4e}" izz="{I[2, 2]:.4e}"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="{name}.obj" scale="0.001 0.001 0.001"/></geometry>
      <material name="{d['colour']}"/>
    </visual>
{chr(10).join(col)}
  </link>
</robot>
"""
    with open(os.path.join(OUT, name, f"{name}.urdf"), "w") as f:
        f.write(txt)


def write_usda(name, mesh, pieces, colour_rgb, mp):
    try:
        from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Sdf, Gf, Vt
    except Exception:
        return False
    path = os.path.join(OUT, name, f"{name}.usda")
    stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, f"/{name}")
    stage.SetDefaultPrim(root.GetPrim())
    prim = root.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    mapi = UsdPhysics.MassAPI.Apply(prim)
    m = mp["typical"]
    I = to_si_inertia(m["inertia_g_mm2"])
    evals, evecs = np.linalg.eigh(I)
    if np.linalg.det(evecs) < 0:
        evecs[:, 2] *= -1
    q = Rotation.from_matrix(evecs).as_quat()   # x y z w
    mapi.CreateMassAttr(float(m["mass_g"] / 1000))
    mapi.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) * 1e-3 for v in m["com_mm"]]))
    mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(*[float(v) for v in evals]))
    mapi.CreatePrincipalAxesAttr(Gf.Quatf(float(q[3]), float(q[0]), float(q[1]), float(q[2])))
    # materials
    looks = UsdGeom.Scope.Define(stage, f"/{name}/Looks")
    vis = UsdShade.Material.Define(stage, f"/{name}/Looks/visual")
    sh = UsdShade.Shader.Define(stage, f"/{name}/Looks/visual/shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*[c / 255 for c in colour_rgb]))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    vis.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    phys = UsdShade.Material.Define(stage, f"/{name}/Looks/PLA_physics")
    pm = UsdPhysics.MaterialAPI.Apply(phys.GetPrim())
    pm.CreateStaticFrictionAttr(FRICTION["PLA_on_PLA"]["static"])
    pm.CreateDynamicFrictionAttr(FRICTION["PLA_on_PLA"]["dynamic"])
    pm.CreateRestitutionAttr(FRICTION["restitution"])
    pm.CreateDensityAttr(0.0)
    # visual mesh
    vm = UsdGeom.Mesh.Define(stage, f"/{name}/visual")
    vm.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*(v * 1e-3)) for v in mesh.vertices.astype(float)]))
    vm.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(mesh.faces)))
    vm.CreateFaceVertexIndicesAttr(Vt.IntArray(mesh.faces.flatten().tolist()))
    vm.CreateSubdivisionSchemeAttr("none")
    vm.CreateDisplayColorAttr([Gf.Vec3f(*[c / 255 for c in colour_rgb])])
    UsdShade.MaterialBindingAPI.Apply(vm.GetPrim()).Bind(vis)
    # collision pieces
    cs = UsdGeom.Xform.Define(stage, f"/{name}/collision")
    UsdGeom.Imageable(cs).CreatePurposeAttr(UsdGeom.Tokens.guide)
    for i, p in enumerate(pieces):
        pmsh = piece_mesh(p)
        cm = UsdGeom.Mesh.Define(stage, f"/{name}/collision/c{i:02d}_{p['name']}")
        cm.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*(v * 1e-3)) for v in pmsh.vertices.astype(float)]))
        cm.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(pmsh.faces)))
        cm.CreateFaceVertexIndicesAttr(Vt.IntArray(pmsh.faces.flatten().tolist()))
        cm.CreateSubdivisionSchemeAttr("none")
        UsdPhysics.CollisionAPI.Apply(cm.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(cm.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
        UsdShade.MaterialBindingAPI.Apply(cm.GetPrim()).Bind(phys, UsdShade.Tokens.weakerThanDescendants, "physics")
    stage.GetRootLayer().customLayerData = {"generator": "build_parts.py", "frame": "origin bottom-face centre, +Z up, X along length"}
    stage.Save()
    return True


def pick_faces(name, meta, mesh):
    h = meta["h"]
    L, W = meta["L"], meta["W"]
    st = meta["studs"]
    if not meta["pickable"]:
        return []
    across = (min(L, W) - 1.6) / 2 - CUP_R
    if name == "E2_robot_body":
        across = (W - 1.6) / 2 - CUP_R
    along = (min(math.hypot(*p) for p in st) - STUD_R - CUP_R) if st else None
    if name == "A_cube_60":
        return [dict(name="any_face (top shown)", centre_mm=[0, 0, 60], normal=[0, 0, 1], flat_mm="56 x 56", cup_room_mm=7.0)]
    if name == "C_tower_block":
        return [dict(name="top", centre_mm=[0, 0, 30], normal=[0, 0, 1], flat_mm="dia 62", cup_room_mm=10.0,
                     note="Fusion notes quote 9 mm (allowing for the 0.8 mm edge break)")]
    if name == "B_regular_pyramid":
        out = []
        tri = mesh.facets_normal
        areas = mesh.facets_area
        for n, a, f in zip(tri, areas, mesh.facets):
            if a < 2000 or n[2] < -0.9:
                continue
            c = mesh.triangles_center[np.concatenate([f])].mean(0)
            out.append(dict(name="sloped face", centre_mm=np.round(c, 2).tolist(), normal=np.round(n, 4).tolist(),
                            flat_mm=f"triangle, area {a:.0f} mm2, incircle ~66 dia", cup_room_mm=12.3))
        return out
    room = min(along, across) if along is not None else across
    out = [dict(name="top", centre_mm=[0, 0, h], normal=[0, 0, 1], cup_room_mm=round(room, 2),
                cup_room_along_mm=None if along is None else round(along, 2), cup_room_across_mm=round(across, 2))]
    if name == "D7_tall_brick_2x4":
        out.append(dict(name="long side (-Y/+Y)", centre_mm=[0, -32, h / 2], normal=[0, -1, 0], flat_mm="~124 x 75", cup_room_mm=16.5,
                        note="needs a tilted cup; printed wall, seal untested"))
        out.append(dict(name="end (+X/-X)", centre_mm=[64, 0, h / 2], normal=[1, 0, 0], flat_mm="~60 x 75", cup_room_mm=9.0,
                        note="when the brick stands on end this face is the top"))
    return out


def rest_poses(name, meta):
    poses = [dict(name="upright (design frame)", rotation_rpy_deg=[0, 0, 0], translation_mm=[0, 0, 0], height_on_table_mm=meta["h"] + (STUD_H if meta["studs"] else 0))]
    if name == "D7_tall_brick_2x4":
        poses.append(dict(name="standing on end (-X end face down)", rotation_rpy_deg=[0, 90, 0], translation_mm=[0, 0, 64],
                          height_on_table_mm=128.0,
                          note="R = Ry(+90deg) maps the -X end face to z=0 after +64 mm lift; studs then point along -X. Top pick face is the +X end (60 x 75 flat)."))
    return poses


# --------------------------------------------------------------------------------------
def build(names):
    os.makedirs(OUT, exist_ok=True)
    pj_path = os.path.join(HERE, "parts.json")
    allj = json.load(open(pj_path)) if os.path.exists(pj_path) else {}
    allj.setdefault("parts", {})
    for name in names:
        d = PARTS[name]
        print(f"[{name}] building ...", flush=True)
        solid, meta = d["fn"]()
        assert solid.isValid(), name
        pdir = os.path.join(OUT, name)
        os.makedirs(os.path.join(pdir, "collision"), exist_ok=True)
        cq.exporters.export(cq.Workplane().add(solid), os.path.join(pdir, f"{name}.step"))
        stl = os.path.join(pdir, f"{name}.stl")
        cq.exporters.export(cq.Workplane().add(solid), stl, tolerance=0.05, angularTolerance=0.2)   # chord error <= 0.05 mm
        mesh = trimesh.load(stl, force="mesh")
        mesh.merge_vertices()
        if not mesh.is_watertight and name in ("A_cube_60", "B_regular_pyramid"):
            # OCC leaves a few unshared seam edges at the spherical vertex blends of these fully
            # filleted convex solids; their convex hull is the same surface and is watertight.
            mesh = mesh.convex_hull
        assert mesh.is_watertight, f"{name}: mesh not watertight"
        mesh.export(stl)                       # binary STL, merged
        mesh.export(os.path.join(pdir, f"{name}.obj"))
        pieces = collision_model(name, meta, mesh)
        for i, p in enumerate(pieces):
            piece_mesh(p).export(os.path.join(pdir, "collision", f"{name}_c{i:02d}.obj"))
            p["obj"] = f"collision/{name}_c{i:02d}.obj"
        with open(os.path.join(pdir, f"{name}_collision.json"), "w") as f:
            json.dump(dict(part=name, units="mm", frame="origin bottom-face centre, +Z up, X along length",
                           note="Convex pieces. 'box' = centre+size; 'convex' = hull vertices; studs also carry a cylinder primitive_equivalent.",
                           pieces=pieces), f, indent=1)
        mp = mass_props(mesh)
        colour = APPEARANCE[d["colour"]]["suggested_albedo_srgb"]
        write_urdf(name, d, pieces, colour, mp)
        usd_ok = write_usda(name, mesh, pieces, colour, mp)
        bb = solid.BoundingBox()
        ext = mesh.extents                     # exact-ish (OCC bounding boxes carry tolerance padding)
        vol = solid.Volume() / 1000.0
        stud_top = meta["h"] + STUD_H if meta["studs"] else meta["h"]
        entry = dict(
            files=dict(step=f"parts/{name}/{name}.step", stl=f"parts/{name}/{name}.stl", obj=f"parts/{name}/{name}.obj",
                       collision_json=f"parts/{name}/{name}_collision.json", urdf=f"parts/{name}/{name}.urdf",
                       usda=f"parts/{name}/{name}.usda" if usd_ok else None),
            description=(PARTS[name]["fn"].__doc__ or "").strip() if name[0] in "ABCE" or name.startswith("D3") else
                        f"{name}: brick on the 32 mm stud system (Fusion make())",
            priority=d["priority"],
            dims_mm=dict(bbox_x=round(float(ext[0]), 2), bbox_y=round(float(ext[1]), 2), bbox_z=round(float(ext[2]), 2),
                         body_length=meta["L"], body_width=meta["W"], body_height=meta["h"],
                         course_height=meta["h"], top_of_studs=stud_top),
            studs_top_mm=[[x, y, meta["h"]] for x, y in meta["studs"]],
            sockets_bottom_mm=[[x, y, 0.0] for x, y in meta["sockets"]],
            pick_faces=pick_faces(name, meta, mesh),
            pickable=meta["pickable"],
            rest_poses=rest_poses(name, meta),
            volume_cm3=dict(brep=round(vol, 2), mesh=round(mesh.volume / 1000, 2), fusion_reported=d["fusion_cm3"]),
            mass=dict(
                solid_100pct_g=round(mp["solid"]["mass_g"], 1),
                typical_print_g=round(mp["typical"]["mass_g"], 1),
                typical_solid_fraction=round(mp["typical"]["solid_fraction"], 3),
                typical_shell_fraction_of_volume=round(mp["typical"]["shell_fraction_of_volume"], 3),
                method=(f"Shell + infill voxel model ({VOXEL} mm voxels, partial-volume weighted): shell = material within "
                        f"{WALLS * LINE_W:.1f} mm of the outline in each layer ({WALLS} perimeters x {LINE_W} mm, i.e. a 1.2 mm inward "
                        f"offset of the side walls, including socket and stud walls) plus top/bottom skins {TB_LAYERS * LAYER_H:.1f} mm thick "
                        f"({TB_LAYERS} layers x {LAYER_H} mm) measured vertically, at full density; the remaining interior at "
                        f"{int(round(INFILL * 100))} % infill; PLA {PLA_DENSITY} g/cm3; scaled to the exact "
                        f"B-rep volume. Ignores slicer details (gap fill, infill pattern, seams, supports under the arch). "
                        f"Expect +-15 %. WEIGH THE REAL PARTS and override."),
            ),
            centre_of_mass_mm=dict(solid=np.round(mp["solid"]["com_mm"], 3).tolist(), typical=np.round(mp["typical"]["com_mm"], 3).tolist()),
            inertia_about_com=dict(units="kg*m^2, part axes",
                                   solid=np.round(to_si_inertia(mp["solid"]["inertia_g_mm2"]), 9).tolist(),
                                   typical=np.round(to_si_inertia(mp["typical"]["inertia_g_mm2"]), 9).tolist()),
            friction=dict(on_PLA=FRICTION["PLA_on_PLA"], on_aluminium=FRICTION["PLA_on_aluminium"], on_paper=FRICTION["PLA_on_paper"]),
            material=dict(name="PLA", colour=d["colour"], alt_colours=d.get("alt_colours", []),
                          appearance=APPEARANCE[d["colour"]]),
            collision=dict(pieces=len(pieces), note="socket-aware convex decomposition; see README_CAD.md"),
        )
        allj["parts"][name] = entry
        print(f"  bbox {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.2f} | {vol:.1f} cm3 | solid {mp['solid']['mass_g']:.0f} g, "
              f"typical {mp['typical']['mass_g']:.0f} g | {len(pieces)} collision pieces | usd {usd_ok}", flush=True)
    allj["system"] = dict(
        units="mm (geometry), g / kg*m^2 (mass), degrees",
        frame="origin = centre of bottom face, +Z up, length along X; E-part front = -Y face",
        stud=dict(pitch=PITCH, root_dia=2 * STUD_R, top_dia=round(2 * R_TOP, 3), height=STUD_H, taper_deg=TAPER, top_fillet=STUD_TOP_FILLET),
        socket=dict(mouth_dia=2 * SOCK_R, radial_clearance=CLEAR, depth=SOCK_D, air_above_stud=SOCK_D - STUD_H, lead_in_chamfer=LEADIN,
                    rule="a socket under every grid position (except arch: feet only; legs: 4 end positions)"),
        course_height=H, baseplate_thickness=0.3 * PITCH,
        stud_rule="studs on top only where the 42 mm cup keeps >= 5 mm room: hypot(x,y) - 9.6 >= 26",
        edges=dict(vertical_corner_fillet=CORNER, underside_fillet=UNDER_FILLET, top_edge_chamfer=TOP_CHAMFER),
        suction_cup=dict(lip_dia=2 * CUP_R, min_room=ROOM),
        stacking=dict(
            seat_height="upper part bottom = lower part body top (flat on flat); studs never bear load (0.5 mm air)",
            allowed_offsets="straight on top, or shifted along X (or Y on wide parts) by multiples of 32 mm so every lower stud under the upper footprint meets an upper socket",
            self_align_capture_mm=round((SOCK_R + LEADIN) - (R_TOP - STUD_TOP_FILLET), 2),
            rotation="robot cannot rotate parts; keep long axes parallel. 90 deg crossings work geometrically on the 32 mm grid for 2xN parts but are untested",
            incompatibilities=["E1_robot_legs has sockets only at the 4 end positions: it cannot sit on parts with studs at x=+-16 (e.g. D5 baseplate); it sits on the table",
                               "E3_robot_head and D4_cap_2x2 have no studs: nothing stacks on them",
                               "D3 arch: only the feet have sockets; studs of the part below must fall under the feet or inside the 128 x 64 opening"],
        ),
        hackathon_table_2026_12_05=dict(
            observed="D2-style 2x4 bricks (2 studs each end, clear middle) printed in TAN and WHITE; D7-style tall bricks standing on end; green and orange 60 mm cubes",
            appearance=APPEARANCE,
        ),
        friction=FRICTION,
    )
    with open(pj_path, "w") as f:
        json.dump(allj, f, indent=1)
    print("wrote", pj_path)


if __name__ == "__main__":
    want = sys.argv[1:]
    # Default: the brick family, robot figure and cube. B pyramid and C tower block are
    # kept as builders but skipped unless asked for by name (python build_parts.py B C).
    names = [n for n in PARTS if (not want and PARTS[n]["priority"] < 3) or any(n.startswith(w) for w in want)]
    build(names)
