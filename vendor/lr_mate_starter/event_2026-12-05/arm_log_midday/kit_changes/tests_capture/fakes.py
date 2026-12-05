"""Fake webcams for the capture tests (no hardware): frames come at a fixed rate like a real camera, and each
frame's content is a pure function of its number, so a test can check a frame was not changed."""
from __future__ import annotations

import threading
import time

import numpy as np


def make_frame(k: int, w: int, h: int) -> np.ndarray:
    """Frame number k: a deterministic pattern, with k written into the first 4 pixels of row 0."""
    y = np.arange(h, dtype=np.uint32)[:, None]
    x = np.arange(w, dtype=np.uint32)[None, :]
    base = ((x * 3 + y * 5 + k * 7) % 251).astype(np.uint8)
    f = np.dstack([base, np.roll(base, k % 17, axis=1), 255 - base]).copy()
    f[0, 0:4, 0] = [(k >> s) & 0xFF for s in (24, 16, 8, 0)]
    return f


def frame_id(f: np.ndarray) -> int:
    b = [int(v) for v in f[0, 0:4, 0]]
    return (b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3]


class FakeCam:
    """grab() waits for the next frame time (like a webcam at `fps`); retrieve() returns it; read() = both."""

    def __init__(self, fps: float = 30.0, w: int = 320, h: int = 180):
        self.fps, self.w, self.h = fps, w, h
        self.t0 = time.monotonic()
        self.k = -1
        self.grabs = 0
        self.taken = {}                     # frame number -> monotonic time it was "taken"
        self.lock = threading.Lock()
        self.released = False

    def grab(self):
        if self.released:
            return False
        nxt = self.t0 + (self.k + 1) / self.fps
        d = nxt - time.monotonic()
        if d > 0:
            time.sleep(d)
        with self.lock:
            self.k = max(self.k + 1, int((time.monotonic() - self.t0) * self.fps))
            self.taken[self.k] = time.monotonic()
            self.grabs += 1
        return True

    def retrieve(self, *a):
        return True, make_frame(self.k, self.w, self.h)

    def read(self):
        ok = self.grab()
        return (ok, make_frame(self.k, self.w, self.h)) if ok else (False, None)

    def isOpened(self):
        return not self.released

    def release(self):
        self.released = True

    def set(self, *a):
        return True

    def get(self, *a):
        return 0.0
