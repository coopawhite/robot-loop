"""Realism of sim, translated and real frames: what `look` finds, the colour statistics, and a blind real-or-not test.
look runs in any checkout (PYTHONPATH=CHECKOUT); score, hsv and blind run here. See realism.md for the commands.
"""

import argparse
import base64
import glob
import json
import math
import os
import random
import sys
from pathlib import Path

import cv2
import numpy as np

FULL = (1920, 1080)
SIM = "/private/tmp/claude-501/s/472834116084/scratchpad/sim_f24b_x/telemetry/raw/sim/2026-12-05"
# kraft-card khaki: the main band, and the extra boxes of fix/khaki-vision (#272)
KHAKI = {
    "main": [((10, 32, 80), (24, 120, 175))],
    "fix": [
        ((10, 32, 80), (24, 120, 175)),
        ((8, 32, 80), (9, 90, 175)),
        ((8, 121, 65), (20, 150, 100)),
    ],
}


def pairs(pattern):
    """(id, cam_a path, cam_b path) for a glob with {cam} in it."""
    out = []
    for a in sorted(glob.glob(pattern.format(cam="cam_a"))):
        b = a.replace("cam_a", "cam_b")
        if os.path.exists(b):
            out.append(
                (a.split("/")[-2] if "images" not in a else a.split("/")[-3], a, b)
            )
    return out


def look(a):
    from robot_loop.adapters import block_file
    from robot_loop.adapters.robot import calibration, cameras
    from robot_loop.adapters.robot.vision import (
        detect_markers,
        make_vision,
        pixels_to_sheet,
    )

    vis = make_vision(
        calibration.load("calibration/robot.json"),
        [cameras.load(cameras.path_for(n)) for n in ("cam_a", "cam_b")],
        block_file.load(),
    )
    for i, pa, pb in pairs(a.pattern):
        frames = [
            cv2.resize(cv2.imread(p), FULL, interpolation=cv2.INTER_CUBIC)
            for p in (pa, pb)
        ]
        marks = [detect_markers(f) for f in frames]
        row = {
            "set": a.name,
            "id": i,
            "markers": [len([k for k in m if 0 <= k < 24]) for m in marks],
            "sheet": [pixels_to_sheet(m) is not None for m in marks],
        }
        try:
            row["seen"] = [
                {
                    "kind": b.kind,
                    "colour": b.colour,
                    "x": b.x,
                    "y": b.y,
                    "top": b.top,
                    "angle": b.angle,
                }
                for b in vis(frames)
            ]
        except Exception as e:  # noqa: BLE001
            row["seen"], row["error"] = None, type(e).__name__
        print(json.dumps(row), flush=True)


def truth_for(set_name, i, labels):
    """Visible bricks: the sim's truth by id, or the hand labels (khaki, yellow) for real frames."""
    if set_name == "real":
        return labels.get(i)
    sys.path.insert(0, os.path.dirname(__file__))
    from measure import visible

    ep = glob.glob(f"{SIM}/{i}*")[0]
    return visible(json.load(open(f"{ep}/episode.json"))["truth"])


def score(a):
    from robot_loop.domain.model import Block
    from robot_loop.domain.perception import match

    labels = json.loads(Path(a.labels).read_text())
    rows = [
        json.loads(line)
        for f in a.files
        for line in Path(f).read_text().splitlines()
        if line.startswith("{")
    ]
    table = {}
    for r in rows:
        t = truth_for(r["set"], r["id"], labels)
        if t is None:
            continue
        s = table.setdefault(
            r["set"],
            {
                "pairs": 0,
                "sheet": 0,
                "markers": [],
                "look_fail": 0,
                "khaki": [0, 0],
                "yellow": [0, 0],
                "extra": 0,
                "err": [],
            },
        )
        s["pairs"] += 1
        s["sheet"] += sum(r["sheet"])
        s["markers"] += r["markers"]
        if r["seen"] is None:
            s["look_fail"] += 1
        seen = [Block(**b) for b in r["seen"] or []]
        if r["set"] == "real":
            for c, n in zip(("khaki", "yellow"), t):
                got = sum(b.colour == c for b in seen)
                s[c][0] += min(got, n)
                s[c][1] += n
                s["extra"] += max(0, got - n)
        else:
            m, extra = match(t, seen, 40)
            for x in m:
                c = "khaki" if "khaki" in x.truth.kind else "yellow"
                s[c][1] += 1
                s[c][0] += x.seen is not None
                if x.seen:
                    s["err"].append(
                        math.dist((x.truth.x, x.truth.y), (x.seen.x, x.seen.y))
                    )
            s["extra"] += len(extra)
    for k, s in table.items():
        print(
            json.dumps(
                {
                    "set": k,
                    "pairs": s["pairs"],
                    "sheet_found": f"{s['sheet']}/{2 * s['pairs']}",
                    "markers_mean": round(float(np.mean(s["markers"])), 1),
                    "look_fail": s["look_fail"],
                    "khaki": f"{s['khaki'][0]}/{s['khaki'][1]}",
                    "yellow": f"{s['yellow'][0]}/{s['yellow'][1]}",
                    "extra": s["extra"],
                    "err_med_mm": round(float(np.median(s["err"])), 1)
                    if s["err"]
                    else None,
                }
            )
        )


def regions(f):
    """Masks for the sheet's white, the bricks on it, and everything off the sheet, from the frame's own markers."""
    from robot_loop.adapters.robot.vision import (
        SHEET_H_MM,
        SHEET_W_MM,
        detect_markers,
        pixels_to_sheet,
    )

    h = pixels_to_sheet(detect_markers(f))
    if h is None:
        return None
    c = np.array(
        [[0, 0], [SHEET_W_MM, 0], [SHEET_W_MM, SHEET_H_MM], [0, SHEET_H_MM]], np.float64
    )
    poly = cv2.perspectiveTransform(c.reshape(-1, 1, 2), np.linalg.inv(h)).reshape(
        -1, 2
    )
    sheet = np.zeros(f.shape[:2], np.uint8)
    cv2.fillConvexPoly(sheet, np.round(poly).astype(np.int32), 255)
    hsv = cv2.cvtColor(f, cv2.COLOR_BGR2HSV)
    coloured = (hsv[..., 1] > 50) & (hsv[..., 2] > 50)
    wide = cv2.dilate(sheet, np.ones((61, 61), np.uint8)) > 0
    bricks = coloured & wide
    white = (sheet > 0) & ~bricks & (hsv[..., 2] > 120)
    return {"sheet": white, "bricks": bricks, "background": ~wide}


def hists(paths):
    """Normalised H, S and V histograms per region over all frames, and the bricks' pixels."""
    acc = {
        r: [np.zeros(b) for b in (36, 32, 32)]
        for r in ("sheet", "bricks", "background")
    }
    px = []
    for p in paths:
        f = cv2.resize(cv2.imread(p), (1280, 720), interpolation=cv2.INTER_AREA)
        m = regions(f)
        if m is None:
            continue
        hsv = cv2.cvtColor(f, cv2.COLOR_BGR2HSV)
        for r, mask in m.items():
            for k, (bins, top) in enumerate(((36, 180), (32, 256), (32, 256))):
                acc[r][k] += np.histogram(hsv[..., k][mask], bins, (0, top))[0]
        px.append(hsv[m["bricks"]])
    return {
        r: [h / max(h.sum(), 1) for h in v] for r, v in acc.items()
    }, np.concatenate(px) if px else np.zeros((0, 3))


def emd(p, q):
    """Earth mover's distance between two 1-D histograms, in bins."""
    return float(np.abs(np.cumsum(p) - np.cumsum(q)).sum())


def in_boxes(px, boxes):
    hit = np.zeros(len(px), bool)
    for lo, hi in boxes:
        hit |= np.all((px >= lo) & (px <= hi), axis=1)
    return hit


def khaki_split(px):
    """The bricks' pixels split in two by k-means on S and V; khaki is the greyer cluster."""
    if len(px) < 50:
        return px[:0]
    data = px[:, 1:].astype(np.float32)
    _, lab, centre = cv2.kmeans(
        data,
        2,
        None,
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.5),
        5,
        cv2.KMEANS_PP_CENTERS,
    )
    return px[lab.ravel() == int(np.argmin(centre[:, 0]))]


def hsv_cmd(a):
    sets = dict(s.split("=", 1) for s in a.sets)
    stats = {k: hists(sorted(glob.glob(v))) for k, v in sets.items()}
    ref, _ = stats["real"]
    for k, (h, px) in stats.items():
        row = {"set": k}
        for r in ("sheet", "bricks", "background"):
            row[r] = {c: round(emd(h[r][i], ref[r][i]), 2) for i, c in enumerate("HSV")}
            row[r]["inter"] = round(
                float(
                    np.mean([np.minimum(h[r][i], ref[r][i]).sum() for i in range(3)])
                ),
                2,
            )
        kh = khaki_split(px)
        row["khaki_px"] = len(kh)
        if len(kh):
            row["khaki_median_hsv"] = [int(x) for x in np.median(kh, axis=0)]
            for name, boxes in KHAKI.items():
                row[f"khaki_in_{name}"] = round(float(in_boxes(kh, boxes).mean()), 2)
        print(json.dumps(row), flush=True)


def blind(a):
    from openai import OpenAI

    from robot_loop.adapters.openai_llm import best_model

    c = OpenAI()
    model = best_model(m.id for m in c.models.list().data)
    fake, real = sorted(glob.glob(a.fake)), sorted(glob.glob(a.real))
    rng = random.Random(a.seed)
    right, tokens = 0, [0, 0]

    def url(p):
        _, b = cv2.imencode(
            ".jpg",
            cv2.resize(cv2.imread(p), (640, 360), interpolation=cv2.INTER_AREA),
            [cv2.IMWRITE_JPEG_QUALITY, 85],
        )
        return "data:image/jpeg;base64," + base64.b64encode(b.tobytes()).decode()

    fakes = rng.sample(fake, len(fake)) * (a.n // len(fake) + 1)
    for k in range(a.n):
        f, r = fakes[k], rng.choice(real)
        real_first = rng.random() < 0.5
        x, y = (r, f) if real_first else (f, r)
        resp = c.responses.create(
            model=model,
            reasoning={"effort": "low"},
            input=[
                {
                    "role": "user",
                    "content": [
                        {
                            "type": "input_text",
                            "text": "One of these two pictures is a real webcam photo of a robot cell; the other was made by a computer from a simulator render. Which one is the real photo? Answer with one letter, A or B.",
                        },
                        {"type": "input_image", "image_url": url(x)},
                        {"type": "input_image", "image_url": url(y)},
                    ],
                }
            ],
        )
        said = resp.output_text.strip().upper()[:1]
        right += (said == "A") == real_first
        tokens[0] += resp.usage.input_tokens
        tokens[1] += resp.usage.output_tokens
    lo, hi = wilson(right, a.n)
    print(
        json.dumps(
            {
                "set": a.name,
                "model": model,
                "pairs": a.n,
                "judge_right": right,
                "rate": round(right / a.n, 2),
                "wilson95": [round(lo, 2), round(hi, 2)],
                "tokens_in_out": tokens,
            }
        )
    )


def wilson(k, n, z=1.96):
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


def grid(a):
    """One row per episode and camera: raw | p3 | fallback a | fallback b | real, labelled."""
    O = "/Users/paul/Documents/dev/robot-loop_data/imagegen"
    rows = []
    for ep, real in zip(a.episodes, a.reals):
        e = glob.glob(f"{SIM}/{ep}*")[0]
        name = os.path.basename(e)
        for cam in a.cams:
            paths = [
                f"{e}/images/before-{cam}.jpg",
                f"{O}/p3/{name}/before-{cam}.png",
                f"{O}/fallback-a-cal/{name}/before-{cam}.png",
                f"{O}/fallback-b2-cal/{name}/before-{cam}.png",
                f"{real}/{cam}.jpg",
            ]
            cells = []
            for label, p in zip(
                (
                    "sim render",
                    "full-frame edit (p3)",
                    "fallback a: masked edit",
                    "fallback b: composite",
                    "real webcam",
                ),
                paths,
            ):
                im = cv2.resize(cv2.imread(p), (480, 270), interpolation=cv2.INTER_AREA)
                cv2.rectangle(im, (0, 0), (480, 26), (0, 0, 0), -1)
                cv2.putText(
                    im,
                    label,
                    (8, 19),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (255, 255, 255),
                    1,
                    cv2.LINE_AA,
                )
                cells.append(im)
            rows.append(np.hstack(cells))
    cv2.imwrite(a.out, np.vstack(rows))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("grid")
    p.add_argument("out")
    p.add_argument("--episodes", nargs="+")
    p.add_argument("--reals", nargs="+")
    p.add_argument("--cams", nargs="+", default=["cam_a"])
    p = sub.add_parser("look")
    p.add_argument("name")
    p.add_argument("pattern")
    p = sub.add_parser("score")
    p.add_argument("files", nargs="+")
    p.add_argument("--labels", required=True)
    p = sub.add_parser("hsv")
    p.add_argument("sets", nargs="+", help="NAME=GLOB, one of them real")
    p = sub.add_parser("blind")
    p.add_argument("name")
    p.add_argument("fake")
    p.add_argument("real")
    p.add_argument("--n", type=int, default=40)
    p.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    {"look": look, "score": score, "hsv": hsv_cmd, "blind": blind, "grid": grid}[a.cmd](
        a
    )


if __name__ == "__main__":
    main()
