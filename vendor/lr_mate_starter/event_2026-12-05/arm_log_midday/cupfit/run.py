"""Measure every shot, then fit: 2-parameter cup offset (both R conventions), cup offset + constant world shift, wrist slope."""
from __future__ import annotations

import json
import math
import sys

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, "/home/claude/cupfit")

import measure  # noqa: E402
from fit import BASE, fit_angle, rot, rows_for  # noqa: E402


def lsq(rows, sign, shift):
    A, b = [], []
    for r in rows:
        Ri = rot(BASE + sign * r["r15"])
        A.append(np.hstack([Ri, np.eye(2)]) if shift else Ri)
        b.append(np.array(r["m"]) - [r["fx"], r["fy"]])
    A, b = np.vstack(A), np.concatenate(b)
    p, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = (b - A @ p).reshape(-1, 2)
    dof = max(1, len(b) - A.shape[1])
    s2 = float((res ** 2).sum() / dof)
    sd = np.sqrt(np.diag(s2 * np.linalg.inv(A.T @ A)))
    return p, sd, res, float(np.sqrt((res ** 2).sum(1).mean()))


def main():
    meas = measure.main()
    print("shots:", [m["shot"] for m in meas])
    print("\ncam_a vs cam_b (topin fit): position mm, angle deg")
    for m in meas:
        a, b = m["cams"]["cam_a"], m["cams"]["cam_b"]
        if a and b:
            a, b = a["topin"], b["topin"]
            da = abs((a["angle"] - b["angle"] + 90) % 180 - 90)
            print(f"  {m['shot']:11s} {math.hypot(a['X'] - b['X'], a['Y'] - b['Y']):5.2f}  {da:4.1f}")
        else:
            print(f"  {m['shot']:11s} missing in one camera")
    for mode in ("topin", "iou"):
        for incl in (False, True):
            rows = rows_for(meas, mode, ("cam_a", "cam_b"), incl)
            print(f"\n== {mode}, yellow_1 {'included' if incl else 'excluded'}, n={len(rows)}")
            for shift in (False, True):
                for sign in (+1, -1):
                    p, sd, res, rms = lsq(rows, sign, shift)
                    s = f"  R=39.125{'+' if sign > 0 else '-'}R15 {'c+shift' if shift else 'c only '}: c=({p[0]:6.2f},{p[1]:6.2f})+-{sd[0]:.2f}"
                    if shift:
                        s += f"  shift=({p[2]:6.2f},{p[3]:6.2f})+-{sd[2]:.2f}"
                    s += f"  rms {rms:5.2f}  max {np.max(np.hypot(*res.T)):5.2f}"
                    print(s)
            for sl in (+1, -1):
                off, ares = fit_angle(rows, sl)
                print(f"  angle slope {sl:+d}: long axis = {off:6.2f} {'+' if sl > 0 else '-'} R15  rms {np.sqrt(np.mean(np.square(ares))):5.2f}  max {np.max(np.abs(ares)):5.2f}")
            if mode == "topin":
                p2, _, res2, _ = lsq(rows, +1, False)
                p4, _, res4, _ = lsq(rows, +1, True)
                off, ares = fit_angle(rows, +1)
                print("  per shot: R15, world offset (meas - flange), resid c-only(+), resid c+shift(+), angle resid")
                for r, e2, e4, ea in zip(rows, res2, res4, ares):
                    print(f"    {r['shot']:11s} {r['r15']:6.1f}  ({r['m'][0] - r['fx']:6.2f},{r['m'][1] - r['fy']:6.2f})  "
                          f"{math.hypot(*e2):5.2f}  ({e4[0]:5.2f},{e4[1]:5.2f}) {math.hypot(*e4):4.2f}  {ea:5.2f}")


if __name__ == "__main__":
    main()
