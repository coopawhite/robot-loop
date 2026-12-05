"""OpenAI's Responses API: the best reasoning model the key can use, and one structured JSON answer from it.

Needs OPENAI_API_KEY, which the SDK reads from the environment.
"""

import re

PATTERN = re.compile(r"^gpt-(\d+)(?:\.(\d+))?(?:-(sol|pro))?$")
TIERS = {"sol": 2, "pro": 1, None: 0}


def best_model(ids) -> str:
    """The newest general GPT model, preferring its sol, then pro, tier; dated, mini, codex and other variants are left out."""
    ranked = [
        ((int(m[1]), int(m[2] or 0), TIERS[m[3]]), i) for i in ids if (m := PATTERN.match(i))
    ]
    if not ranked:
        raise RuntimeError("no GPT model on this key")
    return max(ranked)[1]


def client():
    from openai import OpenAI

    return OpenAI()


def ask(llm, model: str, instructions: str, text: str, schema: dict, name: str = "proposal") -> str:
    """The model's answer to text, as JSON text that follows schema."""
    response = llm.responses.create(
        model=model,
        instructions=instructions,
        input=text,
        reasoning={"effort": "high"},
        text={"format": {"type": "json_schema", "name": name, "schema": schema, "strict": True}},
    )
    return response.output_text
