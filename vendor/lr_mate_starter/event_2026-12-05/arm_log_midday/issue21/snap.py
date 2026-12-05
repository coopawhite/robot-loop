"""Saves one full-size JPEG from each webcam to ~/arm_pictures/SHOT_LABEL.jpg, and reports whether focus locked.

python snap.py SHOT [cameras, such as 0,1,2,3 or cam_a:1,cam_b:2] [--focus N|auto] [--no-mjpg] [--out DIR]

Same arguments and file names as the snap.py in issue #21, with three changes (5 Dec 2026):
  --focus  default 0, the focus the robot_lab kit (realcam/cams.json) locks and calibrated its cameras at.
           The issue's script used 20, which would move the focus away from that calibration.  'auto' leaves
           autofocus on.  A warning is printed when a camera does not take the setting.
  MJPG     asked for by default, like the kit, so 1920x1080 comes at a usable frame rate (--no-mjpg to skip).
  log      each camera's result is also appended to ~/arm_pictures/snap_log.jsonl (for the section 3 answer).
Exit 0 = all saved, 2 = saved with a warning, 1 = a named camera (or every camera) failed.
OpenCV only; nothing here talks to the robot.
"""

import json
import sys
import time
from pathlib import Path

import cv2


def parse(argv):
    pos, opts = [], {"focus": "0", "mjpg": True, "out": None, "fake": False}
    it = iter(argv)
    for a in it:
        if a == "--focus":
            opts["focus"] = next(it)
        elif a.startswith("--focus="):
            opts["focus"] = a.split("=", 1)[1]
        elif a == "--no-mjpg":
            opts["mjpg"] = False
        elif a == "--out":
            opts["out"] = next(it)
        elif a == "--fake":                # tests: a made-up camera, no device is opened
            opts["fake"] = True
        else:
            pos.append(a)
    shot = pos[0] if pos else "test"
    spec = pos[1] if len(pos) > 1 else "0,1,2,3"
    cameras = [c.split(":") if ":" in c else (f"dev{c}", c) for c in spec.split(",")]
    focus = None if str(opts["focus"]).lower() in ("auto", "none") else float(opts["focus"])
    return shot, cameras, focus, opts


class FakeCap:
    """Stands in for cv2.VideoCapture in tests: a grey picture with the device number, refuses focus on odd devices."""

    def __init__(self, device):
        import numpy as np
        self.device = int(device)
        self.props = {}
        img = np.full((1080, 1920, 3), 128, np.uint8)
        cv2.putText(img, f"fake {device}", (100, 540), cv2.FONT_HERSHEY_SIMPLEX, 8, (0, 0, 0), 20)
        self.img = img

    def isOpened(self):
        return True

    def set(self, prop, v):
        if prop in (cv2.CAP_PROP_AUTOFOCUS, cv2.CAP_PROP_FOCUS) and self.device % 2:
            return False
        self.props[prop] = v
        return True

    def get(self, prop):
        return float(self.props.get(prop, -1))

    def read(self):
        return True, self.img.copy()

    def release(self):
        pass


def sharpness(frame) -> float:
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(g, cv2.CV_64F).var())


def main(argv=None):
    shot, cameras, focus, opts = parse(sys.argv[1:] if argv is None else argv)
    out = Path(opts["out"]) if opts["out"] else Path.home() / "arm_pictures"
    out.mkdir(parents=True, exist_ok=True)
    bad, saved, warned = 0, 0, 0
    for label, device in cameras:
        if opts["fake"]:
            cap, api = FakeCap(device), "FAKE"
        else:
            for backend, api in ((cv2.CAP_DSHOW, "DSHOW"), (cv2.CAP_MSMF, "MSMF")):
                cap = cv2.VideoCapture(int(device), backend)
                if cap.isOpened():
                    break
                cap.release()
            else:
                print(f"{label} (device {device}): cannot open (another program using it?)")
                bad += 0 if label.startswith("dev") else 1     # 'ids' tries 0..3: a missing device is fine
                continue
        if opts["mjpg"]:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        if focus is None:
            af_off, focus_set, focus_read = False, False, None
        else:
            af_off = bool(cap.set(cv2.CAP_PROP_AUTOFOCUS, 0))
            focus_set = bool(cap.set(cv2.CAP_PROP_FOCUS, focus))
            focus_read = cap.get(cv2.CAP_PROP_FOCUS)
        time.sleep(0 if opts["fake"] else 1.0)
        ok, frame = False, None
        for _ in range(15):  # the driver queues old frames
            ok, frame = cap.read()
        cap.release()
        if not ok or frame is None:
            print(f"{label} (device {device}): opened with {api} but gave no picture")
            bad += 1
            continue
        path = out / f"{shot}_{label}.jpg"
        cv2.imwrite(str(path), frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
        h, w = frame.shape[:2]
        sharp = sharpness(frame)
        print(f"{label} (device {device}): {api} {w}x{h}, autofocus off {af_off}, focus set {focus_set}, saved {path}")
        if focus is not None and (not af_off or not focus_set
                                  or (focus_read is not None and focus_read >= 0 and abs(focus_read - focus) > 1)):
            warned += 1
            print(f"  WARNING {label}: focus not locked at {focus:g} (autofocus off {af_off}, focus set {focus_set},"
                  f" reads back {focus_read})")
        if (w, h) != (1920, 1080):
            warned += 1
            print(f"  WARNING {label}: picture is {w}x{h}, not 1920x1080")
        rec = {"t": time.strftime("%Y-%m-%d %H:%M:%S"), "shot": shot, "label": label, "device": int(device),
               "backend": api, "size": [w, h], "focus_asked": focus, "autofocus_off": af_off,
               "focus_set": focus_set, "focus_read": focus_read, "sharpness": round(sharp, 1), "file": path.name}
        with open(out / "snap_log.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps(rec) + "\n")
        saved += 1
    return 1 if bad or not saved else (2 if warned else 0)


if __name__ == "__main__":
    sys.exit(main())
