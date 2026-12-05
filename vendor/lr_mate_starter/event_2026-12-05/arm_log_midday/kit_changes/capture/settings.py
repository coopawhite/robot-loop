"""Settings and folders for capture/ (no camera or robot code here)."""
from __future__ import annotations

import copy
import json
import os
import re
import time

PKG = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(PKG)
CONFIG = os.path.join(PKG, "config.json")

DEFAULTS = {
    "tap": {"enabled": False, "robot": True, "robot_hz": 2, "regs_every": 0, "screens": True},
    "video": {"fps": 10, "scale": 0.5, "segment_s": 30, "codecs": [["mp4v", ".mp4"], ["MJPG", ".avi"]],
              "mjpg_quality": 80},
    "stills": {"every_s": 10, "jpeg_quality": 95},
    "queue_frames": 48,
    "robot": {"host": "192.168.1.10", "hz": 4, "regs_every": 2, "timeout_s": 1.0},
    "screens": {"every_s": 5, "jpeg_quality": 70, "max_width": 2560},
    "record": {"roles": ["A", "B", "wrist"], "max_minutes": 240, "min_free_gb": 5},
    "pack": {"max_thumbs": 300, "thumb_width": 240},
}


def config_path() -> str:
    return os.environ.get("CAPTURE_CONFIG") or CONFIG


def _merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def load() -> dict:
    p = config_path()
    try:
        with open(p, encoding="utf-8") as f:
            return _merge(DEFAULTS, json.load(f))
    except (OSError, ValueError):
        return copy.deepcopy(DEFAULTS)


def save_tap_enabled(on: bool) -> str:
    """Rewrite only tap.enabled in the settings file (everything else kept)."""
    p = config_path()
    try:
        with open(p, encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError):
        d = copy.deepcopy(DEFAULTS)
    d.setdefault("tap", {})["enabled"] = bool(on)
    tmp = p + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(d, f, indent=1)
        f.write("\n")
    os.replace(tmp, p)
    return p


def capture_root() -> str:
    d = os.environ.get("CAPTURE_ROOT") or os.path.join(ROOT, "runs", "capture")
    os.makedirs(d, exist_ok=True)
    return d


def runs_root() -> str:
    """runs/ (the kit's); CAPTURE_RUNS overrides (tests)."""
    return os.environ.get("CAPTURE_RUNS") or os.path.join(ROOT, "runs")


def stop_file() -> str:
    return os.path.join(capture_root(), "STOP")


def safe(label: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", str(label or "")).strip("_")[:48] or "session"


def stamp() -> str:
    return time.strftime("%Y%m%d_%H%M%S")


def cam_name(role: str) -> str:
    """A -> cam_a, B -> cam_b, wrist -> cam_wrist (the team's naming, issue 21 section 7)."""
    return "cam_" + safe(role).lower()


def free_gb(path: str) -> float:
    import shutil
    try:
        return shutil.disk_usage(path).free / 1e9
    except OSError:
        return float("nan")
