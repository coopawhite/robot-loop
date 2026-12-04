#!/usr/bin/env python3
"""Check the cell model against FANUC's published figures and the real arm's test results.
Run:  python verify.py     (needs: pip install yourdfpy numpy)"""
import math, sys, numpy as np, yourdfpy
r = yourdfpy.URDF.load("urdf/lrmate200ic5l_cell.urdf")
J = [r.joint_map[n] for n in r.actuated_joint_names]
ok = True
def row(what, model, spec, tol):
    global ok
    good = abs(model - spec) <= tol; ok &= good
    print(f"  {'OK  ' if good else 'DIFF'} {what:<34} model {model:8.1f}   published {spec:8.1f}")
print("Against the LR Mate 200iC/5L data sheet")
for j, rng, spd in zip(J, [340, 230, 373, 380, 240, 720], [270, 270, 270, 450, 450, 720]):
    row(f"{j.name} range, deg", math.degrees(j.limit.upper - j.limit.lower), rng, 6)
    row(f"{j.name} speed, deg/s", math.degrees(j.limit.velocity), spd, 1)
o = [j.origin[:3, 3] for j in J]
reach = (o[1][0] + o[2][2] + math.hypot(o[3][2], o[4][0])) * 1000
row("reach to J5 centre, mm", reach, 892, 1)
row("max height of J5 centre above base, mm", (o[0][2] + o[2][2] + math.hypot(o[3][2], o[4][0])) * 1000, 1147, 1)
row("rear reach to J5 centre, mm", (o[2][2] + math.hypot(o[3][2], o[4][0]) - o[1][0]) * 1000, 742, 1)
row("robot mass, kg", sum(l.inertial.mass for l in r.robot.links if l.name.startswith(("base_link", "link_"))), 29, 0.01)
print("Against the real arm, 1 December (tool pointing down, tool offset taken as zero)")
L2, L3 = o[2][2], math.hypot(o[3][2], o[4][0])
for (x, y, z), real in (((695, 4, 434), True), ((695, 204, 434), False)):
    d = math.hypot(math.hypot(x, y) / 1000 - o[1][0], z / 1000 + o[5][0])
    good = (d <= L2 + L3) == real; ok &= good
    print(f"  {'OK  ' if good else 'DIFF'} X {x} Y {y} Z {z}: model {'reaches' if d <= L2 + L3 else 'cannot reach'} ({(L2 + L3 - d) * 1000:+.0f} mm), real arm {'reached' if real else 'refused'}")
r.update_cfg(np.zeros(6)); p = r.get_transform("flange", "fanuc_world")[:3, 3] * 1000
row("zero pose flange X, mm", p[0], 565, 0.1); row("zero pose flange Z, mm", p[2], 475, 0.1)
print("ALL OK" if ok else "SOME DIFFERENCES"); sys.exit(0 if ok else 1)
