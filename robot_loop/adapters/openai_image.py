"""OpenAI's image edit API: the newest GPT image model the key lists, and one edited picture from it.

Needs OPENAI_API_KEY, which the SDK reads from the environment.
"""

import base64
import re

PATTERN = re.compile(r"^gpt-image-(\d+)(?:\.(\d+))?(?:-([a-z]+))?$")


def best_model(ids, variant: str | None = None) -> str:
    """The newest undated GPT image model, of the named variant (such as sunburst or flare) when one is given."""
    ranked = [
        ((int(m[1]), int(m[2] or 0)), i)
        for i in ids
        if (m := PATTERN.match(i)) and (variant is None or m[3] == variant)
    ]
    if not ranked:
        raise RuntimeError("no GPT image model on this key")
    return max(ranked)[1]


def edit(
    images,
    model: str,
    prompt: str,
    size: str,
    quality: str,
    mask: bytes | None = None,
    client=None,
):
    """The model's edit of the first of images (name, bytes) pairs, the rest being references, as (PNG bytes, usage dict)."""
    if client is None:
        from openai import OpenAI

        client = OpenAI()
    extra = {"mask": ("mask.png", mask, "image/png")} if mask else {}
    response = client.images.edit(
        model=model,
        image=[
            (name, data, "image/jpeg" if name.endswith(".jpg") else "image/png")
            for name, data in images
        ],
        prompt=prompt,
        size=size,
        quality=quality,
        output_format="png",
        **extra,
    )
    usage = response.usage.model_dump() if response.usage else {}
    return base64.b64decode(response.data[0].b64_json), usage
