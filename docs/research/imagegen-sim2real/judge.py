"""Blind realism: shows a GPT model a shuffled pair (translated sim, real) and asks which is the real webcam photo."""

import base64
import glob
import json
import random
import sys

from openai import OpenAI

from robot_loop.adapters.openai_llm import best_model

c = OpenAI()
model = best_model(m.id for m in c.models.list().data)
fake = sorted(glob.glob(sys.argv[1]))
real = sorted(glob.glob(sys.argv[2]))
rng = random.Random(1)
n = int(sys.argv[3])
right = 0


def url(p):
    import cv2

    _ok, b = cv2.imencode(
        ".jpg", cv2.resize(cv2.imread(p), (640, 360)), [cv2.IMWRITE_JPEG_QUALITY, 85]
    )
    return "data:image/jpeg;base64," + base64.b64encode(b.tobytes()).decode()


for k in range(n):
    f, r = rng.choice(fake), rng.choice(real)
    real_first = rng.random() < 0.5
    a, b = (r, f) if real_first else (f, r)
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
                    {"type": "input_image", "image_url": url(a)},
                    {"type": "input_image", "image_url": url(b)},
                ],
            }
        ],
    )
    said = resp.output_text.strip().upper()[:1]
    right += (said == "A") == real_first
print(
    json.dumps(
        {"model": model, "pairs": n, "judge_right": right, "rate": round(right / n, 2)}
    )
)
