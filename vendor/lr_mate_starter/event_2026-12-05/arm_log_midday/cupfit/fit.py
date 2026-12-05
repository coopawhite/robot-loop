"""Fit the cup offset c (centre = flange + Rot(R) c) and the wrist-angle slope from measure.json."""
from __future__ import annotations

import json
import math
import sys

import numpy as np

BASE = 39.125


def rot(a):
    a = math.radians(a)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def fit_c(rows, sign):
    A, b = [], []
    for r in rows:
        A.append(rot(BASE + sign * r["r15"]))
        b.append(np.array(r["m"]) - [r["fx"], r["fy"]])
    A, b = np.vstack(A), np.concatenate(b)
    c, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = (b - A @ c).reshape(-1, 2)
    return c, res


def wrap(a, p=180.0):
    return (a + p / 2) % p - p / 2


def fit_angle(rows, s):
    d = [wrap(r["ang"] - s * r["r15"]) for r in rows]
    z = np.mean([complex(math.cos(math.radians(2 * x)), math.sin(math.radians(2 * x))) for x in d])
    off = math.degrees(math.atan2(z.imag, z.real)) / 2
    res = [wrap(x - off) for x in d]
    return off % 180, res


def rows_for(meas, mode, cams, include_yellow):
    out = []
    for m in meas:
        if m["shot"] == "yellow_1" and not include_yellow:
            continue
        got = [m["cams"][c][mode] for c in cams if m["cams"].get(c)]
        if not got:
            continue
        X = np.mean([g["X"] for g in got])
        Y = np.mean([g["Y"] for g in got])
        z = np.mean([complex(math.cos(math.radians(2 * g["angle"])), math.sin(math.radians(2 * g["angle"]))) for g in got])
        ang = (math.degrees(math.atan2(z.imag, z.real)) / 2) % 180
        out.append({"shot": m["shot"], "fx": m["fx"], "fy": m["fy"], "r15": m["r15"], "m": [X, Y], "ang": ang})
    return out


def report(meas, mode="topin", cams=("cam_a", "cam_b"), include_yellow=False, verbose=True):
    rows = rows_for(meas, mode, cams, include_yellow)
    out = {}
    for sign in (+1, -1):
        c, res = fit_c(rows, sign)
        n = len(rows)
        rms = float(np.sqrt(np.mean(np.sum(res ** 2, 1))))
        dof = max(1, 2 * n - 2)
        se = float(np.sqrt(np.sum(res ** 2) / dof))
        out[sign] = (c, res, rms, se)
    for s in (+1, -1):
        off, ares = fit_angle(rows, s)
        out[f"ang{s}"] = (off, ares)
    if verbose:
        print(f"== mode {mode} cams {cams} yellow_1 {'in' if include_yellow else 'out'}  n={len(rows)}")
        for sign in (+1, -1):
            c, res, rms, se = out[sign]
            print(f"  R = 39.125 {'+' if sign > 0 else '-'} R15: c = ({c[0]:6.2f}, {c[1]:6.2f})  rms resid {rms:5.2f} mm  "
                  f"(per-axis sd {se:.2f}, c sd ~{se / math.sqrt(len(rows)):.2f})  max {np.max(np.hypot(*res.T)):.2f}")
        for s in (+1, -1):
            off, ares = out[f"ang{s}"]
            print(f"  angle slope {s:+d}: offset {off:6.2f} deg  rms {np.sqrt(np.mean(np.square(ares))):6.2f}  max {np.max(np.abs(ares)):6.2f}")
        best = +1 if out[+1][2] < out[-1][2] else -1
        c = out[best][0]
        print(f"  per shot (R = 39.125 {'+' if best > 0 else '-'} R15), residual world mm and tool-frame mm:")
        for r, e in zip(rows, out[best][1]):
            et = rot(BASE + best * r["r15"]).T @ e
            print(f"    {r['shot']:11s} R15 {r['r15']:6.1f} meas ({r['m'][0]:8.2f},{r['m'][1]:7.2f}) world-off "
                  f"({r['m'][0]-r['fx']:6.2f},{r['m'][1]-r['fy']:6.2f})  resid ({e[0]:5.2f},{e[1]:5.2f}) |{math.hypot(*e):4.2f}|  "
                  f"tool ({et[0]:5.2f},{et[1]:5.2f})  ang {r['ang']:6.1f}")
    return out


if __name__ == "__main__":
    meas = json.load(open(sys.argv[1] if len(sys.argv) > 1 else "/home/claude/cupfit/measure.json"))
    for mode in ("topin", "iou"):
        report(meas, mode)
    report(meas, "topin", ("cam_a",))
    report(meas, "topin", ("cam_b",))
    report(meas, "topin", include_yellow=True)
