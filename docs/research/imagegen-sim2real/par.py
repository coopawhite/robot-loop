"""Throughput of image edits: calls a minute for a given number of input images per call and parallel requests."""

import glob
import json
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import openai
from openai import OpenAI

c = OpenAI(max_retries=0)
nimg, par, n = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3])
eps = sorted(glob.glob("../sim_f24b_x/telemetry/raw/sim/2026-12-05/*"))[:n]
refs = [Path(f"real/{r}/cam_a.jpg").read_bytes() for r in ("0758ed85", "08becc02")]
t0 = time.time()
stats = {"ok": 0, "429": 0}


def one(ep):
    imgs = [
        ("r.jpg", Path(ep + "/images/before-cam_a.jpg").read_bytes(), "image/jpeg")
    ] + [(f"f{i}.jpg", refs[i], "image/jpeg") for i in range(nimg - 1)]
    while True:
        try:
            c.images.edit(
                model="gpt-image-2.6-sunburst",
                image=imgs,
                prompt="Make it photorealistic.",
                size="1280x720",
                quality="low",
            )
            stats["ok"] += 1
            return
        except openai.RateLimitError:
            stats["429"] += 1
            time.sleep(3)


with ThreadPoolExecutor(par) as ex:
    list(ex.map(one, eps))
m = (time.time() - t0) / 60
print(
    json.dumps(
        {
            "images_per_call": nimg,
            "parallel": par,
            "calls": n,
            "minutes": round(m, 2),
            "calls_per_min": round(n / m, 1),
            "429s": stats["429"],
        }
    )
)
