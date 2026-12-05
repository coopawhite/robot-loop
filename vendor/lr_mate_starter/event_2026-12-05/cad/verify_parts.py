#!/usr/bin/env python3
"""
verify_parts.py - checks the parts written by build_parts.py and renders previews.

    /home/claude/venv312/bin/python verify_parts.py

Checks
  1. dimensions (mesh bounding box vs design numbers)
  2. meshes watertight / consistent winding / single body
  3. volume vs the figures Fusion reported on 3 Dec 2026 (% difference)
  4. stud-in-socket fit: D2 on D2 at z = 38.4 -> interference volume, radial and top clearance
     (plus a negative control: 16 mm off-grid MUST interfere)
  5. stacking compatibility matrix: every upper part on every studded part at 32 mm offsets
  6. collision model: coverage of the true solid, excess, D2-on-D2 collision pieces do not overlap
  7. URDF parses and its mesh files exist; USD opens and carries mass + collision
  8. preview PNGs per part, stacked demo (D5 + 2 x D2 + D4 cap) and robot figure (E1+E2+E3)
Writes verify_results.json and previews/*.png.
"""
import json
import os
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
import manifold3d as mf
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

HERE = os.path.dirname(os.path.abspath(__file__))
PJ = json.load(open(os.path.join(HERE, "parts.json")))
PARTS = PJ["parts"]
SYS = PJ["system"]
PREV = os.path.join(HERE, "previews")
os.makedirs(PREV, exist_ok=True)

EXPECT = {  # design bounding boxes (incl. studs), mm
    "A_cube_60": (60, 60, 60), "D1_brick_2x3": (96, 64, 45.2), "D2_brick_2x4": (128, 64, 45.2),
    "D3_round_arch_2x6": (192, 64, 83.6), "D4_cap_2x2": (64, 64, 38.4), "D5_baseplate_6x4": (192, 128, 16.4),
    "D7_tall_brick_2x4": (128, 64, 83.6), "E1_robot_legs": (128, 64, 45.2), "E2_robot_body": (156, 64, 45.2),
    "E3_robot_head": (128, 64, 38.4), "B_regular_pyramid": (None, None, 102.2), "C_tower_block": (84, 84, 30),
}


def load(name):
    m = trimesh.load(os.path.join(HERE, PARTS[name]["files"]["stl"]), force="mesh")
    return m


def to_mf(m):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def mfvol(x):
    return x.volume() if callable(getattr(x, "volume", None)) else x.get_volume()


MF = {}


def mfp(name):
    if name not in MF:
        MF[name] = to_mf(load(name))
    return MF[name]


def colmf(name):
    cj = json.load(open(os.path.join(HERE, PARTS[name]["files"]["collision_json"])))
    out = []
    for p in cj["pieces"]:
        out.append(to_mf(trimesh.load(os.path.join(HERE, "parts", name, p["obj"]), force="mesh")))
    return out


def seat_z(lower):
    return PARTS[lower]["dims_mm"]["body_height"]


R = {"dimensions": {}, "mesh": {}, "volume": {}, "fit": {}, "compat": {}, "collision": {}, "files": {}}
ok_all = True

# 1-3 ---------------------------------------------------------------------------------
for name, p in PARTS.items():
    m = load(name)
    ext = m.extents
    exp = EXPECT.get(name)
    dev = max(abs(e - x) for e, x in zip(ext, exp) if x is not None) if exp else None
    R["dimensions"][name] = dict(bbox=np.round(ext, 2).tolist(), expected=exp, max_dev_mm=None if dev is None else round(dev, 3),
                                 ok=bool(dev is None or dev < 0.1))
    bodies = len(m.split(only_watertight=False))
    R["mesh"][name] = dict(watertight=bool(m.is_watertight), winding=bool(m.is_winding_consistent), bodies=bodies,
                           faces=len(m.faces), euler=int(m.euler_number), ok=bool(m.is_watertight and m.is_winding_consistent and bodies == 1))
    f = p["volume_cm3"]["fusion_reported"]
    v = p["volume_cm3"]["brep"]
    R["volume"][name] = dict(brep_cm3=v, mesh_cm3=round(m.volume / 1000, 2), fusion_cm3=f,
                             diff_pct=None if f is None else round(100 * (v - f) / f, 2),
                             ok=bool(f is None or abs(v - f) / f < 0.01))
    ok_all &= R["dimensions"][name]["ok"] and R["mesh"][name]["ok"] and R["volume"][name]["ok"]

# 4 ------------------------------------------------------------------------------------
if "D2_brick_2x4" in PARTS:
    lo = mfp("D2_brick_2x4")
    up = lo.translate([0, 0, 38.4])
    inter = mfvol(lo ^ up)
    gap = lo.min_gap(up, 2.0)
    # radial clearance: lower stud root circle vs upper socket wall at the same height (analytic + sampled)
    s = SYS["socket"]; st = SYS["stud"]
    t = np.tan(np.radians(st["taper_deg"]))
    radial = (s["mouth_dia"] / 2) - (st["root_dia"] / 2)          # same taper, so constant along the stud
    normal_clear = radial * np.cos(np.radians(st["taper_deg"]))
    # sampled: points on the stud flanks of the lower brick, distance to the upper brick
    m = load("D2_brick_2x4")
    pts, fi = trimesh.sample.sample_surface_even(m, 60000)
    sel = (pts[:, 2] > 38.4 + 0.2) & (pts[:, 2] < 38.4 + 6.8 - 1.2)
    up_m = m.copy(); up_m.apply_translation([0, 0, 38.4])
    sd = trimesh.proximity.signed_distance(up_m, pts[sel])     # >0 inside upper (interference), <0 outside
    top_pts = pts[(pts[:, 2] > 38.4 + 6.79)]
    sd_top = trimesh.proximity.signed_distance(up_m, top_pts)
    neg = mfvol(lo ^ lo.translate([16, 0, 38.4]))
    R["fit"] = dict(
        D2_on_D2_interference_mm3=round(inter, 4), min_gap_mm=round(gap, 3),
        radial_clearance_design_mm=round(radial, 3), clearance_normal_to_taper_mm=round(normal_clear, 3),
        stud_flank_to_socket_min_mm_sampled=round(float(-sd.max()), 3), n_flank_samples=int(sel.sum()),
        stud_top_air_mm_sampled=round(float(-sd_top.max()), 3), stud_top_air_design_mm=s["air_above_stud"],
        negative_control_16mm_offgrid_interference_mm3=round(neg, 1),
        self_align_capture_mm=SYS["stacking"]["self_align_capture_mm"],
        ok=bool(inter < 0.05 and neg > 100 and -sd.max() > 0.2),
    )
    ok_all &= R["fit"]["ok"]

# 5 ------------------------------------------------------------------------------------
uppers = [n for n, p in PARTS.items() if p["sockets_bottom_mm"]]
lowers = [n for n, p in PARTS.items() if p["studs_top_mm"]]
for lw in lowers:
    for uw in uppers:
        Ll = 128.0 if lw == "E2_robot_body" else PARTS[lw]["dims_mm"]["body_length"]; Lu = 128.0 if uw == "E2_robot_body" else PARTS[uw]["dims_mm"]["body_length"]
        Wl = PARTS[lw]["dims_mm"]["body_width"]
        nl = round(Ll / 32); nu = round(Lu / 32)
        x0 = 16.0 * ((nl - nu) % 2)                    # odd/even lengths: grids line up at 16 mm + k*32
        kmax = int(((Ll + Lu) / 2 - 32 - x0) // 32)
        dys = [0.0] if Wl <= 64 else [-32.0, 0.0, 32.0]
        good, bad = [], []
        for dy in dys:
            for k in range(-kmax - 1, kmax + 1):
                dx = x0 + 32.0 * k
                if abs(dx) > (Ll + Lu) / 2 - 32 + 1e-6:
                    continue
                v = mfvol(mfp(lw) ^ mfp(uw).translate([dx, dy, seat_z(lw)]))
                (good if v < 0.05 else bad).append([dx, dy] if len(dys) > 1 else dx)
        R["compat"][f"{uw} on {lw}"] = dict(ok_offsets=good, interfering_offsets=bad)

# 6 ------------------------------------------------------------------------------------
for name in PARTS:
    pcs = colmf(name)
    u = mf.Manifold.batch_boolean(pcs, mf.OpType.Add) if len(pcs) > 1 else pcs[0]
    sol = mfp(name)
    vs = mfvol(sol)
    cov = mfvol(sol ^ u) / vs
    exc = mfvol(u - sol) / vs
    R["collision"][name] = dict(pieces=len(pcs), coverage_pct=round(100 * cov, 2), excess_pct=round(100 * exc, 2))
if "D2_brick_2x4" in PARTS:
    lo = colmf("D2_brick_2x4")
    up = [p.translate([0, 0, 38.4]) for p in lo]
    worst = max(mfvol(a ^ b) for a in lo for b in up)
    R["collision"]["D2_on_D2_collision_overlap_mm3"] = round(worst, 5)
    neg = max(mfvol(a ^ b.translate([16, 0, 0])) for a in lo for b in up)
    R["collision"]["D2_on_D2_collision_16mm_offgrid_overlap_mm3"] = round(neg, 1)
    ok_all &= worst < 0.05

# 7 ------------------------------------------------------------------------------------
try:
    from pxr import Usd, UsdPhysics
except Exception:
    Usd = None
for name, p in PARTS.items():
    d = os.path.join(HERE, "parts", name)
    root = ET.parse(os.path.join(HERE, p["files"]["urdf"])).getroot()
    meshes = [m.get("filename") for m in root.iter("mesh")]
    missing = [m for m in meshes if not os.path.exists(os.path.join(d, m))]
    mass = float(root.find("link/inertial/mass").get("value"))
    usd = None
    if Usd and p["files"]["usda"]:
        st = Usd.Stage.Open(os.path.join(HERE, p["files"]["usda"]))
        prim = st.GetDefaultPrim()
        ncol = sum(1 for q in st.Traverse() if q.HasAPI(UsdPhysics.CollisionAPI))
        usd = dict(mass_kg=round(UsdPhysics.MassAPI(prim).GetMassAttr().Get(), 4), collision_prims=ncol,
                   rigid=prim.HasAPI(UsdPhysics.RigidBodyAPI))
    R["files"][name] = dict(urdf_mass_kg=round(mass, 4), urdf_meshes=len(meshes), missing=missing, usd=usd)
    ok_all &= not missing


# 8 ------------------------------------------------------------------------------------
def draw(ax, mesh, rgb, alpha=1.0):
    tri = mesh.triangles
    n = mesh.face_normals
    light = np.array([0.4, -0.6, 0.7]); light /= np.linalg.norm(light)
    shade = 0.45 + 0.55 * np.clip(n @ light, 0, 1)
    cols = np.clip(np.outer(shade, np.array(rgb) / 255.0), 0, 1)
    pc = Poly3DCollection(tri, facecolors=cols, edgecolors="none", alpha=alpha)
    ax.add_collection3d(pc)


def frame(ax, meshes, title):
    b = np.vstack([m.bounds for m in meshes])
    lo, hi = b.min(0), b.max(0)
    c = (lo + hi) / 2; r = (hi - lo).max() / 2
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(max(0, c[2] - r), c[2] + r)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=28, azim=-58)
    ax.set_xlabel("X mm"); ax.set_ylabel("Y mm"); ax.set_zlabel("Z mm")
    ax.set_title(title, fontsize=10)


def colour(name):
    return PARTS[name]["material"]["appearance"]["suggested_albedo_srgb"]


for name in PARTS:
    m = load(name)
    fig = plt.figure(figsize=(10, 4.6))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    draw(ax, m, colour(name)); frame(ax, [m], f"{name} (top)")
    ax2 = fig.add_subplot(1, 2, 2, projection="3d")
    draw(ax2, m, colour(name)); frame(ax2, [m], "underside"); ax2.view_init(elev=-35, azim=-58)
    fig.tight_layout(); fig.savefig(os.path.join(PREV, f"{name}.png"), dpi=110); plt.close(fig)

if all(n in PARTS for n in ("D5_baseplate_6x4", "D2_brick_2x4", "D4_cap_2x2")):
    T = 9.6
    layout = [("D5_baseplate_6x4", (0, 0, 0), [235, 233, 226]),
              ("D2_brick_2x4", (-32, -32, T), [160, 126, 78]),
              ("D2_brick_2x4", (32, -32, T + 38.4), [235, 233, 226]),
              ("D4_cap_2x2", (64, -32, T + 2 * 38.4), [160, 126, 78])]
    ms, inter = [], []
    for n, t, c in layout:
        mm = load(n); mm.apply_translation(t); ms.append((mm, c))
    for i in range(len(layout)):
        for j in range(i + 1, len(layout)):
            a = mfp(layout[i][0]).translate(layout[i][1]); b = mfp(layout[j][0]).translate(layout[j][1])
            inter.append(mfvol(a ^ b))
    R["fit"]["stack_demo"] = dict(layout=[[n, list(t)] for n, t, _ in layout], max_pair_interference_mm3=round(max(inter), 4))
    ok_all &= max(inter) < 0.05
    fig = plt.figure(figsize=(8, 7)); ax = fig.add_subplot(projection="3d")
    for mm, c in ms:
        draw(ax, mm, c)
    frame(ax, [x for x, _ in ms], "Stack demo: D5 baseplate + D2 (tan) + D2 half-bond (white) + D4 cap")
    fig.tight_layout(); fig.savefig(os.path.join(PREV, "stack_demo.png"), dpi=110); plt.close(fig)

if all(n in PARTS for n in ("E1_robot_legs", "E2_robot_body", "E3_robot_head")):
    layout = [("E1_robot_legs", (0, 0, 0)), ("E2_robot_body", (0, 0, 38.4)), ("E3_robot_head", (0, 0, 76.8))]
    inter = []
    for i in range(3):
        for j in range(i + 1, 3):
            inter.append(mfvol(mfp(layout[i][0]).translate(layout[i][1]) ^ mfp(layout[j][0]).translate(layout[j][1])))
    R["fit"]["robot_figure"] = dict(max_pair_interference_mm3=round(max(inter), 4))
    fig = plt.figure(figsize=(7, 7)); ax = fig.add_subplot(projection="3d")
    ms = []
    for n, t in layout:
        mm = load(n); mm.apply_translation(t); ms.append(mm); draw(ax, mm, colour(n))
    frame(ax, ms, "Robot figure E1 + E2 + E3"); ax.view_init(elev=15, azim=-70)
    fig.tight_layout(); fig.savefig(os.path.join(PREV, "robot_figure.png"), dpi=110); plt.close(fig)

R["all_ok"] = bool(ok_all)
json.dump(R, open(os.path.join(HERE, "verify_results.json"), "w"), indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))

# console summary -----------------------------------------------------------------------
print(f"{'part':22s} {'bbox mm':>22s} {'watertight':>10s} {'vol cm3':>8s} {'Fusion':>7s} {'diff%':>6s} {'col pcs':>7s} {'cover%':>6s} {'excess%':>7s}")
for n in PARTS:
    d, me, v, c = R["dimensions"][n], R["mesh"][n], R["volume"][n], R["collision"][n]
    print(f"{n:22s} {' x '.join(f'{x:.1f}' for x in d['bbox']):>22s} {str(me['ok']):>10s} {v['brep_cm3']:8.1f} "
          f"{'' if v['fusion_cm3'] is None else v['fusion_cm3']:>7} {'' if v['diff_pct'] is None else v['diff_pct']:>6} "
          f"{c['pieces']:7d} {c['coverage_pct']:6.1f} {c['excess_pct']:7.2f}")
print("fit:", json.dumps(R["fit"], indent=1))
print("collision stacking:", R["collision"].get("D2_on_D2_collision_overlap_mm3"), R["collision"].get("D2_on_D2_collision_16mm_offgrid_overlap_mm3"))
print("stacking compatibility (offsets along X in mm that seat cleanly; baseplate: [dx, dy]):")
for k, v in R["compat"].items():
    print(f"  {k:42s} ok {v['ok_offsets']}  interfering {v['interfering_offsets']}")
print("ALL OK" if ok_all else "SOME CHECKS FAILED")
