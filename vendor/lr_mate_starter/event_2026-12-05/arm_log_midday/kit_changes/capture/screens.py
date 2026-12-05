"""Screen grabs of the laptop (what the operator saw), with PIL.ImageGrab when Pillow can grab here.

No new dependency: if Pillow is missing or cannot grab (no desktop, locked screen), grabs are skipped and the
reason is recorded once in the session's events and manifest."""
from __future__ import annotations

import csv
import os
import threading
import time
from typing import Callable, Optional


def default_grab():
    """PIL image of every screen, or raises."""
    from PIL import ImageGrab                       # Pillow is in the kit's requirements.txt
    try:
        return ImageGrab.grab(all_screens=True)
    except TypeError:                               # very old Pillow: no all_screens
        return ImageGrab.grab()


class ScreenGrabber:
    """grab(tag) -> relative path or None.  Writes screens/<n:05d>_<HHMMSS>[_tag].jpg and screens.csv."""

    def __init__(self, folder: str, offset: float, quality: int = 70, max_width: int = 2560,
                 grab_fn: Optional[Callable] = None, note: Callable[[str, dict], None] = lambda k, d: None):
        self.folder, self.offset, self.quality, self.max_width = folder, offset, int(quality), int(max_width)
        self.grab_fn = grab_fn or default_grab
        self.note = note
        self.n, self.bytes, self.failed = 0, 0, None
        self.lock = threading.Lock()
        self.dir = os.path.join(folder, "screens")
        self._csv = None

    def _writer(self):
        if self._csv is None:
            os.makedirs(self.dir, exist_ok=True)
            new = not os.path.isfile(os.path.join(self.folder, "screens.csv"))
            self._fh = open(os.path.join(self.folder, "screens.csv"), "a", newline="", encoding="utf-8")
            self._csv = csv.writer(self._fh)
            if new:
                self._csv.writerow(["n", "t_mono", "t_wall", "wall_iso", "file", "width", "height", "tag"])
        return self._csv

    def grab(self, tag: str = "") -> Optional[str]:
        if self.failed:
            return None
        with self.lock:
            t = time.monotonic()
            try:
                im = self.grab_fn()
            except Exception as e:                  # noqa: BLE001 -- no desktop / no Pillow: skip from now on
                self.failed = f"{type(e).__name__}: {e}"[:200]
                self.note("screens_off", {"reason": self.failed})
                return None
            if im is None:
                return None
            if im.mode not in ("RGB", "L"):
                im = im.convert("RGB")
            if self.max_width and im.width > self.max_width:
                h = int(round(im.height * self.max_width / im.width))
                im = im.resize((self.max_width, h))
            wall = t + self.offset
            name = f"{self.n:05d}_{time.strftime('%H%M%S', time.localtime(wall))}" + (f"_{tag}" if tag else "") + ".jpg"
            rel = f"screens/{name}"
            w = self._writer()
            im.save(os.path.join(self.folder, "screens", name), "JPEG", quality=self.quality)
            self.bytes += os.path.getsize(os.path.join(self.folder, "screens", name))
            w.writerow([self.n, f"{t:.4f}", f"{wall:.4f}", _iso(wall), rel, im.width, im.height, tag])
            self._fh.flush()
            self.n += 1
            return rel

    def close(self):
        with self.lock:
            if self._csv is not None:
                self._fh.close()
                self._csv = None


def _iso(wall: float) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(wall)) + f".{int((wall % 1) * 1000):03d}"
