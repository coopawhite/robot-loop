"""The coarse VLA: a vision model behind an OpenAI-compatible chat completions endpoint, such as OpenAI's or Workers AI's."""

import base64
import json
import os
import urllib.request

BASE_URL = "https://api.openai.com/v1"
TIMEOUT_S = 30


class ChatVision:
    """Asks `model` at `base_url` with the prompt and JPEG pictures in one user message."""

    def __init__(self, model: str, key: str, base_url: str = BASE_URL):
        self.model, self.key, self.base_url = model, key, base_url.rstrip("/")

    def answer(self, prompt: str, images: dict[str, bytes]) -> str:
        content = [{"type": "text", "text": prompt}] + [
            {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + base64.b64encode(body).decode()}}
            for _, body in sorted(images.items())
        ]
        request = urllib.request.Request(
            f"{self.base_url}/chat/completions",
            data=json.dumps({"model": self.model, "messages": [{"role": "user", "content": content}]}).encode(),
            headers={"Authorization": f"Bearer {self.key}", "Content-Type": "application/json"},
        )
        with urllib.request.urlopen(request, timeout=TIMEOUT_S) as reply:
            body = json.loads(reply.read())
        try:
            return body["choices"][0]["message"]["content"]
        except (KeyError, IndexError, TypeError) as e:
            raise ValueError(f"the vla reply holds no answer: {e!r}") from e


def from_env() -> ChatVision:
    """The model named by VLA_MODEL, with VLA_API_KEY and an optional VLA_BASE_URL; raises KeyError naming a missing one."""
    return ChatVision(os.environ["VLA_MODEL"], os.environ["VLA_API_KEY"], os.environ.get("VLA_BASE_URL", BASE_URL))
