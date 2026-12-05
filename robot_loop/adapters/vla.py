"""The coarse VLA: the local `claude` or `grok` CLI in headless mode, signed in as you, answering about the table's pictures.

Each call runs from an empty folder with a short system prompt and no tools, hooks, memory or saved session.
"""

import base64
import json
import subprocess
import tempfile

PLANNERS = ("claude", "grok")
SYSTEM = "You plan pick-and-place steps for a robot arm from pictures of its table. Answer with JSON only."
GROK_NOTE = "Everything you need is in this message; answer now with the JSON alone, without tools or files."
TIMEOUT_S = {"claude": 60, "grok": 120}  # grok takes about 17 s a call, claude about 3 s


def claude_call(prompt: str, images: dict[str, bytes], model: str, binary: str) -> tuple[list[str], str]:
    """The claude command and its stdin: one stream-json user message holding the pictures and the prompt."""
    content = [
        {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": base64.b64encode(b).decode()}}
        for _, b in sorted(images.items())
    ] + [{"type": "text", "text": prompt}]
    argv = [
        binary, "-p", "--input-format", "stream-json", "--output-format", "stream-json", "--verbose",
        "--tools", "", "--no-session-persistence", "--disable-slash-commands", "--setting-sources", "",
        "--settings", json.dumps({"disableAllHooks": True}), "--system-prompt", SYSTEM,
    ] + (["--model", model] if model else [])
    return argv, json.dumps({"type": "user", "message": {"role": "user", "content": content}}) + "\n"


def grok_call(prompt: str, images: dict[str, bytes], model: str, binary: str) -> tuple[list[str], str]:
    """The grok command: the pictures and the prompt as ACP content blocks, and no stdin. Grok on Cursor-managed
    inference ignores a replaced system prompt, so the prompt carries it too."""
    blocks = [
        {"type": "image", "data": base64.b64encode(b).decode(), "mimeType": "image/jpeg"} for _, b in sorted(images.items())
    ] + [{"type": "text", "text": f"{SYSTEM} {GROK_NOTE}\n\n{prompt}"}]
    argv = [
        binary, "--prompt-json", json.dumps(blocks), "--output-format", "json", "--no-memory", "--no-subagents",
        "--disable-web-search", "--tools", "", "--no-plan", "--max-turns", "3", "--system-prompt-override", SYSTEM,
    ] + (["--model", model] if model else [])
    return argv, ""


CALLS = {"claude": claude_call, "grok": grok_call}


def result_of(stdout: str) -> str:
    """The answer in a headless run's JSON output: one object, or JSON lines ending in the result."""
    try:
        objects = [json.loads(stdout)]
    except json.JSONDecodeError:
        objects = [json.loads(line) for line in stdout.splitlines() if line.startswith("{")]
    results = [o for o in objects if isinstance(o, dict) and "result" in o and "is_error" in o]
    if not results or results[-1]["is_error"] or not results[-1]["result"]:
        raise ValueError(f"the cli gave no answer: {stdout[-300:]!r}")
    return results[-1]["result"]


class CliVision:
    """A `VisionModel` that runs the planner's local CLI once per question."""

    def __init__(self, planner: str, model: str = "", binary: str = ""):
        self.planner, self.model, self.binary = planner, model, binary or planner

    def answer(self, prompt: str, images: dict[str, bytes]) -> str:
        argv, stdin = CALLS[self.planner](prompt, images, self.model, self.binary)
        with tempfile.TemporaryDirectory() as empty:
            try:
                run = subprocess.run(
                    argv, check=False, input=stdin, capture_output=True, text=True, cwd=empty,
                    timeout=TIMEOUT_S[self.planner],
                )
            except subprocess.TimeoutExpired as e:
                raise TimeoutError(f"{self.planner} took over {TIMEOUT_S[self.planner]} s") from e
        if run.returncode:
            raise OSError(f"{self.planner} exited {run.returncode}: {run.stderr[-300:]}")
        return result_of(run.stdout)
