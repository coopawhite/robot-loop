"""Fallbacks that keep the sim's sheet, bricks and arm pixel for pixel and replace only the surroundings and the light.
Commands are in realism.md: `a` or `b` makes frames, `cal` recolours them to the real bricks' and sheet's statistics.
"""

import argparse
import glob
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import openai

from robot_loop.adapters import openai_image
from robot_loop.adapters.robot.vision import (
    SHEET_H_MM,
    SHEET_W_MM,
    detect_markers,
    pixels_to_sheet,
)
from robot_loop.domain.sim2real import cost_usd

sys.path.insert(0, os.path.dirname(__file__))
from measure import SIM_BANDS

ROOT = "/private/tmp/claude-501/s/472834116084/scratchpad/sim_f24b_x/telemetry/raw/sim/2026-12-05"
CAMS, FULL = ("cam_a", "cam_b"), (1280, 720)
LOOK = """Make the bricks and the light look like the real webcam photos: the yellow bricks a saturated amber yellow, about RGB (209, 137, 51) on their lit tops; the tall bricks a dull, muddy olive-khaki, about RGB (115, 92, 75), much greyer than the yellow and far darker than the white sheet; the sheet an off-white in the same warm indoor light and slight blur."""
PROMPT_A = (
    """Image 1 is a render from our robot-cell simulator; the other image is a real webcam photo of the same robot cell from the same camera.
Repaint the transparent area of the mask so it looks like that real webcam's photo of the cell: the real metal plate, brick floor, cables, clutter and warm indoor light. In the opaque area keep every shape, edge and position exactly; only its colour and light may change. """
    + LOOK
)
PROMPT_B = (
    """Image 1 is a photo of a robot cell where the marker sheet, the bricks and the arm were pasted in from a simulator render. Make it look like one real webcam photo by changing only colour, light, shading and noise. Do not move, add, remove or reshape anything. """
    + LOOK
)


def sheet_poly(frame, margin=8.0):
    h = pixels_to_sheet(detect_markers(frame))
    if h is None:
        return None
    c = np.array(
        [
            [-margin, -margin],
            [SHEET_W_MM + margin, -margin],
            [SHEET_W_MM + margin, SHEET_H_MM + margin],
            [-margin, SHEET_H_MM + margin],
        ],
        np.float64,
    )
    return cv2.perspectiveTransform(c.reshape(-1, 1, 2), np.linalg.inv(h)).reshape(
        -1, 2
    )


def keep_mask(f, margin=2.0, grow=3):
    """The sheet, the brick-coloured pixels and the arm's yellow and black, from the flat render."""
    keep = np.zeros(f.shape[:2], np.uint8)
    poly = sheet_poly(f, margin)
    if poly is not None:
        cv2.fillConvexPoly(keep, np.round(poly).astype(np.int32), 255)
    hsv = cv2.cvtColor(f, cv2.COLOR_BGR2HSV)
    for lo, hi in SIM_BANDS.values():
        keep |= cv2.inRange(hsv, lo, hi)
    keep |= cv2.inRange(hsv, (0, 60, 60), (179, 255, 255))  # the arm's yellow
    keep |= cv2.inRange(
        hsv, (0, 0, 0), (179, 255, 90)
    )  # the arm's black and the gripper
    keep = cv2.morphologyEx(keep, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    keep = cv2.morphologyEx(keep, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    return cv2.dilate(keep, np.ones((grow, grow), np.uint8))


def gain(src, model, keep, sigma=4.0):
    """The model's smooth colour change over the kept area, as a per-pixel, per-channel gain on the source."""
    w = cv2.GaussianBlur(keep.astype(np.float32), (0, 0), sigma) + 1e-3
    blur = lambda x: (
        cv2.GaussianBlur(x.astype(np.float32) * keep[..., None], (0, 0), sigma)
        / w[..., None]
    )
    return np.clip((blur(model) + 1) / (blur(src) + 1), 0.4, 1.8)


def compose(sim_up, model, back, keep_up):
    """Kept sim pixels recoloured by the model's gain, over `back`, with a 2 px feather."""
    k = (keep_up > 127).astype(np.float32)
    fg = np.clip(sim_up * gain(sim_up, model, k), 0, 255)
    alpha = cv2.GaussianBlur(k, (0, 0), 1.0)[..., None]
    return (fg * alpha + back * (1 - alpha)).astype(np.uint8)


def real_background(sim_up, real):
    """A real frame of the same camera, warped so its sheet lands on the render's sheet."""
    ps, pr = sheet_poly(sim_up, 0.0), sheet_poly(real, 0.0)
    h = cv2.getPerspectiveTransform(pr.astype(np.float32), ps.astype(np.float32))
    return cv2.warpPerspective(real, h, FULL, borderMode=cv2.BORDER_REFLECT)


def brick_stats(real_dir):
    """Lab mean and spread of the real sheet's white and of the khaki and yellow bricks on it, split by k-means on S and V."""
    px, white = [], []
    for p in sorted(glob.glob(f"{real_dir}/*/cam_*.jpg")):
        f = cv2.resize(cv2.imread(p), FULL, interpolation=cv2.INTER_CUBIC)
        poly = sheet_poly(f, 0.0)
        if poly is None:
            continue
        on = np.zeros(f.shape[:2], np.uint8)
        cv2.fillConvexPoly(on, np.round(poly).astype(np.int32), 255)
        hsv, lab = (
            cv2.cvtColor(f, cv2.COLOR_BGR2HSV),
            cv2.cvtColor(f, cv2.COLOR_BGR2LAB),
        )
        m = (on > 0) & (hsv[..., 1] > 50) & (hsv[..., 2] > 50)
        px.append(np.hstack([hsv[m], lab[m]]))
        white.append(lab[(on > 0) & (hsv[..., 1] < 40) & (hsv[..., 2] > 120)])
    px, white = np.concatenate(px), np.concatenate(white)
    _, lab, c = cv2.kmeans(
        px[:, 1:3].astype(np.float32),
        2,
        None,
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.5),
        5,
        cv2.KMEANS_PP_CENTERS,
    )
    khaki = int(np.argmin(c[:, 0]))
    stats = {
        name: (px[lab.ravel() == k, 3:].mean(0), px[lab.ravel() == k, 3:].std(0))
        for name, k in (("khaki", khaki), ("yellow", 1 - khaki))
    }
    stats["sheet"] = (white.mean(0), white.std(0))
    return stats


def calibrate(img, sim_up, stats):
    """Each brick colour's pixels, shaded sides too, moved in Lab to the real bricks' mean and spread, and the sheet to the real white's mean in proportion to its lightness."""
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32)
    hsv = cv2.cvtColor(sim_up, cv2.COLOR_BGR2HSV)
    bricks = np.zeros(hsv.shape[:2], bool)
    for c, (lo, hi) in SIM_BANDS.items():
        m = cv2.inRange(hsv, (lo[0], lo[1], 60), hi)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        core = cv2.erode(m, np.ones((5, 5), np.uint8)) > 0
        m = cv2.dilate(m, np.ones((3, 3), np.uint8)) > 0
        bricks |= m
        if core.sum() < 50:
            continue
        mu, sd = lab[core].mean(0), lab[core].std(0) + 1e-3
        lab[m] = (lab[m] - mu) * np.minimum(stats[c][1] / sd, 1.5) + stats[c][0]
    poly = sheet_poly(sim_up, 0.0)
    if poly is not None:
        on = np.zeros(hsv.shape[:2], np.uint8)
        cv2.fillConvexPoly(on, np.round(poly).astype(np.int32), 255)
        w = (on > 0) & ~bricks & (hsv[..., 2] > 150) & (hsv[..., 1] < 40)
        paper = (on > 0) & ~bricks
        white = lab[w].mean(0)
        share = np.clip(
            lab[paper][:, :1] / white[0], 0, 1
        )  # markers' black keeps its colour
        lab[paper] += share * (stats["sheet"][0] - white)
    return cv2.cvtColor(np.clip(lab, 0, 255).astype(np.uint8), cv2.COLOR_LAB2BGR)


def call(images, prompt, mask, log, tag):
    model = "gpt-image-2.6-sunburst"
    for wait in (30, 60, 60, 90, 120):
        try:
            png, usage = openai_image.edit(
                images, model, prompt, f"{FULL[0]}x{FULL[1]}", "medium", mask
            )
            log.write(
                json.dumps(
                    {"id": tag, "model": model, "quality": "medium", "usage": usage}
                )
                + "\n"
            )
            log.flush()
            print(tag, f"US${cost_usd(usage):.3f}", flush=True)
            return cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
        except (
            openai.RateLimitError,
            openai.APIConnectionError,
            openai.InternalServerError,
        ) as e:
            print(tag, str(e)[:80], "retry in", wait, flush=True)
            time.sleep(wait)
    raise RuntimeError(tag)


def png(img):
    return cv2.imencode(".png", img)[1].tobytes()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("way", choices=["a", "b", "cal"])
    ap.add_argument("out")
    ap.add_argument("episodes", nargs="+")
    ap.add_argument(
        "--refs", nargs="+", help="real shot folders with cam_a.jpg and cam_b.jpg"
    )
    ap.add_argument(
        "--no-model",
        action="store_true",
        help="for b: skip the image model, so only cal recolours",
    )
    ap.add_argument(
        "--src", help="for cal: a fallback's output folder to recolour into OUT"
    )
    ap.add_argument(
        "--real",
        help="for cal: a folder of real shots to take the bricks' colours from",
    )
    a = ap.parse_args()
    if a.way == "cal":
        stats = brick_stats(a.real)
        for d in sorted(glob.glob(f"{a.src}/*/")):
            name = os.path.basename(d.rstrip("/"))
            ep = f"{ROOT}/{name}"
            os.makedirs(f"{a.out}/{name}", exist_ok=True)
            for cam in CAMS:
                sim_up = cv2.resize(
                    cv2.imread(f"{ep}/images/before-{cam}.jpg"),
                    FULL,
                    interpolation=cv2.INTER_CUBIC,
                )
                cv2.imwrite(
                    f"{a.out}/{name}/before-{cam}.png",
                    calibrate(cv2.imread(f"{d}before-{cam}.png"), sim_up, stats),
                )
        return
    os.makedirs(a.out, exist_ok=True)
    log = open(f"{a.out}/usage.jsonl", "a")  # noqa: SIM115
    for n, prefix in enumerate(a.episodes):
        ep = glob.glob(f"{ROOT}/{prefix}*")[0]
        name = os.path.basename(ep)
        for cam in CAMS:
            dest = f"{a.out}/{name}/before-{cam}.png"
            if os.path.exists(dest):
                continue
            sim = cv2.imread(f"{ep}/images/before-{cam}.jpg")
            keep = keep_mask(sim)
            sim_up = cv2.resize(sim, FULL, interpolation=cv2.INTER_CUBIC)
            keep_up = cv2.resize(keep, FULL, interpolation=cv2.INTER_NEAREST)
            ref = a.refs[n % len(a.refs)]
            real = cv2.resize(
                cv2.imread(f"{ref}/{cam}.jpg"), FULL, interpolation=cv2.INTER_CUBIC
            )
            saved = dest.replace("before-", "model-")
            if a.way == "a":
                mask = cv2.cvtColor(
                    np.dstack([sim[:, :, ::-1], keep_mask(sim, 8.0, 7)]),
                    cv2.COLOR_RGBA2BGRA,
                )
                model = (
                    cv2.imread(saved)
                    if os.path.exists(saved)
                    else call(
                        [
                            ("render.png", png(sim)),
                            ("real0.jpg", Path(f"{ref}/{cam}.jpg").read_bytes()),
                        ],
                        PROMPT_A,
                        png(mask),
                        log,
                        f"a {name[:8]} {cam}",
                    )
                )
                back = model
            else:
                back = real_background(sim_up, real)
                first = np.where(keep_up[..., None] > 127, sim_up, back)
                if a.no_model:
                    model = first
                else:
                    model = (
                        cv2.imread(saved)
                        if os.path.exists(saved)
                        else call(
                            [("composite.png", png(first))],
                            PROMPT_B,
                            None,
                            log,
                            f"b {name[:8]} {cam}",
                        )
                    )
            model = cv2.resize(model, FULL, interpolation=cv2.INTER_AREA)
            os.makedirs(os.path.dirname(dest), exist_ok=True)
            cv2.imwrite(
                dest,
                compose(
                    sim_up.astype(np.float32),
                    model.astype(np.float32),
                    back.astype(np.float32),
                    keep_up,
                ),
            )
            if not a.no_model:
                cv2.imwrite(saved, model)


if __name__ == "__main__":
    main()
