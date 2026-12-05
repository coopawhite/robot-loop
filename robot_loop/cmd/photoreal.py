"""Turns sim bundles' before frames into photoreal ones with an OpenAI image model, keeping the bricks where they are.

OPENAI_API_KEY=... uv run python -m robot_loop.cmd.photoreal BUNDLES --refs DIR... --out DIR [--n 40] [--quality medium] [--model NAME] [--masks DIR]
"""

import argparse
import json
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import openai

from robot_loop.adapters import openai_image
from robot_loop.domain.sim2real import cost_usd, prompt

CAMS = ("cam_a", "cam_b")
SIZE = "1280x720"  # exactly twice the bundles' 640x360 frames


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "bundles",
        type=Path,
        help="a folder holding sim bundles, each an episode.json beside images/",
    )
    ap.add_argument(
        "--refs",
        type=Path,
        nargs="+",
        required=True,
        help="folders of real shots, each with cam_a.jpg and cam_b.jpg",
    )
    ap.add_argument(
        "--out",
        type=Path,
        required=True,
        help="writes OUT/EPISODE_ID/before-CAM.png and OUT/usage.jsonl",
    )
    ap.add_argument("--n", type=int, help="translate only the first n episodes")
    ap.add_argument(
        "--model", help="by default the newest GPT image model the key lists"
    )
    ap.add_argument("--quality", default="medium")
    ap.add_argument(
        "--masks",
        type=Path,
        help="edit masks at MASKS/EPISODE_ID/CAM.png, transparent where the model may paint",
    )
    ap.add_argument("--workers", type=int, default=3)
    a = ap.parse_args()

    model = a.model
    if model is None:
        from openai import OpenAI

        model = openai_image.best_model(m.id for m in OpenAI().models.list().data)
    episodes = sorted(
        p.parent
        for p in a.bundles.rglob("episode.json")
        if (p.parent / "images").is_dir()
    )[: a.n]
    a.out.mkdir(parents=True, exist_ok=True)
    log = (a.out / "usage.jsonl").open("a")
    spent = []

    def one(job):
        ep, cam = job
        out = a.out / ep.name / f"before-{cam}.png"
        if out.exists():
            return
        images = [("render.jpg", (ep / "images" / f"before-{cam}.jpg").read_bytes())]
        images += [
            (f"real{i}.jpg", (r / f"{cam}.jpg").read_bytes())
            for i, r in enumerate(a.refs)
        ]
        mask = (a.masks / ep.name / f"{cam}.png").read_bytes() if a.masks else None
        for wait in (20, 40, 60, 60, 60):
            try:
                png, usage = openai_image.edit(
                    images, model, prompt(mask is not None), SIZE, a.quality, mask
                )
                break
            # The API answers 429 when the per-minute image limit is reached.
            except (
                openai.RateLimitError,
                openai.APIConnectionError,
                openai.InternalServerError,
            ) as e:
                print(
                    f"{ep.name} {cam}: {str(e)[:80]}; trying again in {wait} s",
                    flush=True,
                )
                time.sleep(wait)
            # The safety system sometimes refuses a frame; that frame is skipped.
            except openai.BadRequestError as e:
                print(f"{ep.name} {cam}: refused, {str(e)[:120]}", flush=True)
                return
        else:
            return
        out.parent.mkdir(exist_ok=True)
        out.write_bytes(png)
        spent.append(cost_usd(usage))
        log.write(
            json.dumps(
                {
                    "id": ep.name,
                    "cam": cam,
                    "model": model,
                    "quality": a.quality,
                    "usage": usage,
                }
            )
            + "\n"
        )
        log.flush()

    with ThreadPoolExecutor(a.workers) as pool:
        list(pool.map(one, [(ep, cam) for ep in episodes for cam in CAMS]))
    print(f"{len(spent)} frames with {model} at {a.quality}, about US${sum(spent):.2f}")


if __name__ == "__main__":
    main()
