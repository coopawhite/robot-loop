"""Approach 5: (edge) the edge map of the render as an extra reference; (tile) the sheet area cropped and edited at higher resolution, pasted into p3."""

import glob
import json
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import openai

from robot_loop.adapters import openai_image
from robot_loop.domain.sim2real import cost_usd, prompt

sys.path.insert(0, os.path.dirname(__file__))
from silh import FULL, ROOT, sim_mask

REAL = "/private/tmp/claude-501/s/472834116084/scratchpad/ig/real"
REFS = ("0758ed85", "08becc02")
way, out, ids, quality = sys.argv[1], sys.argv[2], sys.argv[3].split(","), sys.argv[4]
P3 = "/Users/paul/Documents/dev/robot-loop_data/imagegen/p3"
EDGE = "\nThe last image is the exact outline map of image 1: white lines on black. Every edge of every brick, marker and sheet corner in your result must lie exactly on these lines."
TILE = "\nImage 1 is a close crop of the marker sheet and bricks; the real photos show the whole cell. Keep the crop's framing exactly; repaint only the look."
log = open(f"{out}/usage.jsonl", "a")  # noqa: SIM115


def jpg(img):
    return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes()


def call(images, text, size):
    for wait in (20, 40, 60, 60, 90, 120):
        try:
            png, usage = openai_image.edit(
                images, "gpt-image-2.6-sunburst", text, size, quality
            )
            return png, usage
        except (
            openai.RateLimitError,
            openai.APIConnectionError,
            openai.InternalServerError,
        ) as e:
            print("retry", str(e)[:60], flush=True)
            time.sleep(wait)
    raise RuntimeError("gave up")


def one(job):
    eid, cam = job
    ep = glob.glob(f"{ROOT}/{eid}*")[0]
    name = os.path.basename(ep)
    dst = f"{out}/{name}/before-{cam}.png"
    if os.path.exists(dst):
        return
    raw = cv2.imread(f"{ep}/images/before-{cam}.jpg")
    refs = [
        (f"real{i}.jpg", Path(f"{REAL}/{r}/{cam}.jpg").read_bytes())
        for i, r in enumerate(REFS)
    ]
    if way == "edge":
        up = cv2.resize(raw, FULL, interpolation=cv2.INTER_CUBIC)
        e = cv2.Canny(
            cv2.GaussianBlur(cv2.cvtColor(up, cv2.COLOR_BGR2GRAY), (3, 3), 0), 30, 90
        )
        images = (
            [("render.jpg", jpg(raw))]
            + refs
            + [("edges.png", cv2.imencode(".png", e)[1].tobytes())]
        )
        png, usage = call(images, prompt(False) + EDGE, "1280x720")
        res = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
    else:
        up = cv2.resize(raw, (2560, 1440), interpolation=cv2.INTER_CUBIC)
        m = cv2.resize(
            sim_mask(cv2.resize(raw, FULL, interpolation=cv2.INTER_CUBIC)), (2560, 1440)
        )
        from robot_loop.adapters.robot.vision import detect_markers, pixels_to_sheet

        ys, xs = np.nonzero(m)
        x0, x1, y0, y1 = xs.min(), xs.max(), ys.min(), ys.max()
        h = pixels_to_sheet(detect_markers(up))
        if h is not None:
            from robot_loop.adapters.robot.vision import SHEET_H_MM, SHEET_W_MM

            c = cv2.perspectiveTransform(
                np.array(
                    [
                        [0, 0],
                        [SHEET_W_MM, 0],
                        [SHEET_W_MM, SHEET_H_MM],
                        [0, SHEET_H_MM],
                    ],
                    float,
                ).reshape(-1, 1, 2),
                np.linalg.inv(h),
            ).reshape(-1, 2)
            x0, x1, y0, y1 = (
                min(x0, c[:, 0].min()),
                max(x1, c[:, 0].max()),
                min(y0, c[:, 1].min()),
                max(y1, c[:, 1].max()),
            )
        # a 16:9 crop around sheet and bricks, at least 1280 wide, inside the frame
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        w = max(x1 - x0 + 80, (y1 - y0 + 80) * 16 / 9, 1280)
        w = min(w, 2560)
        hh = w * 9 / 16
        X0 = int(np.clip(cx - w / 2, 0, 2560 - w))
        Y0 = int(np.clip(cy - hh / 2, 0, 1440 - hh))
        W, H = int(w), int(hh)
        crop = up[Y0 : Y0 + H, X0 : X0 + W]
        png, usage = call(
            [("render.jpg", jpg(crop))] + refs, prompt(False) + TILE, "1536x864"
        )
        tile = cv2.resize(
            cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR),
            (W, H),
            interpolation=cv2.INTER_AREA,
        )
        base = cv2.resize(cv2.imread(f"{P3}/{name}/before-{cam}.png"), (2560, 1440))
        a = np.zeros((H, W), np.float32)
        a[24:-24, 24:-24] = 1
        a = cv2.GaussianBlur(a, (0, 0), 8)[..., None]
        base[Y0 : Y0 + H, X0 : X0 + W] = (
            tile * a + base[Y0 : Y0 + H, X0 : X0 + W] * (1 - a)
        ).astype(np.uint8)
        res = cv2.resize(base, FULL, interpolation=cv2.INTER_AREA)
    os.makedirs(f"{out}/{name}", exist_ok=True)
    cv2.imwrite(dst, res)
    log.write(
        json.dumps(
            {
                "id": eid,
                "cam": cam,
                "model": "gpt-image-2.6-sunburst",
                "quality": quality,
                "way": way,
                "usage": usage,
            }
        )
        + "\n"
    )
    log.flush()
    print("done", eid, cam, f"${cost_usd(usage):.3f}", flush=True)


with ThreadPoolExecutor(3) as ex:
    list(ex.map(one, [(i, c) for i in ids for c in ("cam_a", "cam_b")]))
