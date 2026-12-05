"""Talking to the build loop: listen for a request, say things back.

    from buildloop import voice
    text = voice.listen()          # the cell microphone for 6 s (offline speech), else typed at the keyboard
    voice.say("Building a wall 4 bricks long.")

listen() reuses the kit's offline speech code: agent/mic.py chooses the microphone (a webcam's first) and
agent/speech.py turns the sound into words (faster-whisper, whisper.cpp, vosk, ... whichever is installed; see
docs/VOICE.md).  With no microphone, no sounddevice package or no speech model it says why and asks for the
request to be typed instead.  say() speaks with Windows' own voice (SAPI through PowerShell, via
agent.mic.say_aloud) on Windows and prints everywhere else.  Every import of audio code is inside the
functions, so this module loads even where numpy / sounddevice / speech engines are missing.
Nothing here moves the robot, and voice is never an approval to move the real arm.
"""
from __future__ import annotations

import sys
from typing import Callable, Optional

RATE = 16000
WORDS = ("brick", "bricks", "wall", "tower", "arch", "house", "row", "khaki", "yellow", "baseplate", "course",
         "courses", "stack", "unstack", "rotate", "robot")


def _record(seconds: float, device=None, out: Callable[[str], None] = print):
    """seconds of 16 kHz mono float32 from the cell microphone (agent.mic)."""
    import numpy as np
    from agent import mic
    d, why = mic.pick_device(device)
    sd = mic._sd()
    out(f"Listening for {seconds:g} s on {d['name']} ({why}) ...")
    rate = int(d.get("rate") or RATE)
    try:
        x = sd.rec(int(seconds * rate), samplerate=rate, channels=1, dtype="float32", device=d["index"])
    except Exception:
        rate = RATE
        x = sd.rec(int(seconds * rate), samplerate=rate, channels=1, dtype="float32", device=d["index"])
    sd.wait()
    x = np.asarray(x, dtype=np.float32).reshape(-1)
    if rate != RATE and len(x):
        x = np.interp(np.linspace(0, len(x) - 1, int(len(x) * RATE / rate)), np.arange(len(x)), x).astype(np.float32)
    return x


def listen(seconds: float = 6, device=None, out: Callable[[str], None] = print,
           ask: Callable[[str], str] = input, typed_only: bool = False) -> str:
    """What was said (tidied text), or what was typed when listening is not possible.  Returns "" if nothing."""
    if not typed_only:
        try:
            from agent import speech
            if not speech.available()["usable"]:
                raise speech.SpeechUnavailable("no speech model is installed on this PC (see docs/VOICE.md)")
            pcm = _record(seconds, device, out)
            text = speech.transcribe_pcm(pcm, parts=WORDS)
            text = (text or "").strip()
            if text.lower().startswith("robot,"):
                text = text[6:].strip()
            if text:
                out(f'Heard: "{text}"')
                return text
            out("I did not catch that.")
        except Exception as e:                           # MicUnavailable, SpeechUnavailable, ImportError, OSError
            why = str(e).split(". ")[0].strip() or type(e).__name__
            out(f"I can't listen right now ({why}).")
    try:
        return (ask("Type what to build (for example: build a wall 4 bricks long): ") or "").strip()
    except (EOFError, KeyboardInterrupt):
        return ""


def say(text: str, platform: Optional[str] = None, out: Callable[[str], None] = print, **kw) -> bool:
    """Say text: Windows' voice (SAPI) on Windows, printed elsewhere (always printed too).  True if spoken.
    kw go to agent.mic.say_aloud (run=, which=, timeout=; the tests use them)."""
    if not text:
        return False
    out(f"Robot: {text}")
    plat = platform or sys.platform
    if not plat.startswith("win"):
        return False
    try:
        from agent import mic
        r = mic.say_aloud(text, platform=plat, **kw)
        return bool(r)
    except Exception as e:
        out(f"(could not speak: {e})")
        return False
