"""ESTIMATE of disk use per minute at the default settings, from a SYNTHETIC 1920x1080 stream (no webcam).

    python tests_capture/measure_disk.py [seconds=60]

Synthetic scene: a lit table with a marker sheet, three moving cubes and sensor noise (sigma 3 grey levels),
fed at 30 grabs/s of simulated time through a real capture session (default fps / scale / stills / codec).
Real C920 footage differs (noise, focus, lighting), so treat the numbers as a guide and check a real session's
manifest.json "bytes" after a minute of recording."""
from __future__ import annotations

import json
import os
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
os.environ.setdefault("CAPTURE_ROOT", tempfile.mkdtemp(prefix="capture_disk_"))
os.environ["CAPTURE_TAP"] = "0"

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from capture import settings as S  # noqa: E402
from capture.session import Session  # noqa: E402


def scene(w=1920, h=1080, seed=0):
    rng = np.random.default_rng(seed)
    y = np.linspace(0, 1, h)[:, None]
    x = np.linspace(0, 1, w)[None, :]
    base = (150 + 40 * x - 30 * y + 8 * np.sin(x * 40) * np.cos(y * 25)).astype(np.float32)
    img = np.dstack([base * 0.95, base, base * 1.05])
    cv2.rectangle(img, (500, 250), (1420, 900), (235, 235, 235), -1)          # the A3 sheet
    for k in range(24):                                                       # its markers
        cx, cy = 560 + (k % 6) * 150, 300 + (k // 6) * 150
        cv2.rectangle(img, (cx, cy), (cx + 70, cy + 70), (20, 20, 20), -1)
        for j in range(4):
            if rng.random() > 0.5:
                cv2.rectangle(img, (cx + 15 + 20 * j, cy + 15), (cx + 30 + 20 * j, cy + 55), (235, 235, 235), -1)
    cv2.rectangle(img, (0, 0), (420, 1080), (60, 70, 80), -1)                 # robot base / clutter
    return img


def main(seconds: float = 60.0):
    cfg = S.load()
    s = Session("disk-estimate", "record", cfg=cfg, robot=False, screens=False, housekeeping=False)
    sinks = {r: s.sink(r) for r in ("A", "B", "wrist")}
    base = {r: scene(seed=i) for i, r in enumerate(sinks)}
    rng = np.random.default_rng(1)
    t0 = time.monotonic()
    n = int(seconds * 30)
    wall = time.time()
    for k in range(n):
        t = t0 + k / 30.0
        for r, sk in sinks.items():
            if not sk.wants(t):
                continue
            f = base[r].copy()
            for j, col in enumerate(((40, 40, 200), (40, 180, 40), (200, 80, 40))):   # moving cubes
                cx = int(700 + 200 * j + 120 * np.sin(k / 60 + j))
                cy = int(500 + 100 * np.cos(k / 45 + j))
                cv2.rectangle(f, (cx, cy), (cx + 110, cy + 110), col, -1)
            f += rng.normal(0, 3, f.shape[:2] + (1,)).astype(np.float32)
            f = np.clip(f, 0, 255).astype(np.uint8)
            while sk.q.full():
                time.sleep(0.005)
            sk.offer(f, t)
    m = s.close()
    cams = m["cameras"]
    vid = sum(sum(seg.get("bytes", 0) for seg in c["segments"]) for c in cams.values())
    stills = m["bytes"] - vid
    per_min = m["bytes"] / (seconds / 60.0)
    out = {"simulated_s": seconds, "codec": m["video"]["codec"], "fps": m["video"]["fps"], "scale": m["video"]["scale"],
           "stills_every_s": m["stills_every_s"], "cameras": len(cams),
           "video_MB": round(vid / 1e6, 1), "stills_and_text_MB": round(stills / 1e6, 1),
           "MB_per_min_3_cams": round(per_min / 1e6, 1),
           "GB_per_hour_3_cams": round(per_min * 60 / 1e9, 2),
           "encode_wall_s": round(time.time() - wall, 1)}
    print(json.dumps(out, indent=1))
    return out


if __name__ == "__main__":
    main(float(sys.argv[1]) if len(sys.argv) > 1 else 60.0)
