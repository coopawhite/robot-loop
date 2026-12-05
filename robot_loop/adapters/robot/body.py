"""The real arm's body: moves through robot_client, checks a limit box first, and sees through up to three webcams.

Alastair passes the controller's address; nothing here holds one.
"""

import math
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from robot_loop.adapters.robot import tool
from robot_loop.adapters.robot.calibration import Calibration
from robot_loop.adapters.robot.vision import Vision, make_vision
from robot_loop.domain.camera import CameraSetup
from robot_loop.domain.model import Block
from robot_loop.domain.servo import Sighting

sys.path.insert(
    0, str(Path(__file__).resolve().parents[3] / "vendor/lr_mate_starter/python")
)
from robot_client import Robot, RobotLinkError

CAMERA_NAMES = ("cam_a", "cam_b", "cam_c")
SNAPSHOT_WIDTH = 640
FOCUS = 0  # C920 focus runs from 0 (far) to 255 (near) in steps of 5
SETTLE_S = 0.25  # pictures for the cup are taken at least this long after the arm arrives
READ_TIMEOUT_S = 1.5


class FrameReader:
    """Grabs from a webcam on its own thread without pause, so the driver queues no old pictures, and decodes the
    first grab that starts at or after the moment a caller asks for."""

    def __init__(self, cap):
        self.cap = cap
        self.cond = threading.Condition()
        self.frame, self.taken, self.want = None, -math.inf, None
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self) -> None:
        while self.running:
            started = time.monotonic()
            if not self.cap.grab():
                time.sleep(0.02)
                continue
            with self.cond:
                want = self.want
            if want is None or started < want:
                continue
            ok, frame = self.cap.retrieve()
            if ok:
                with self.cond:
                    self.frame, self.taken, self.want = frame, started, None
                    self.cond.notify_all()

    def after(self, moment: float, timeout: float) -> np.ndarray | None:
        """A frame whose grab started at or after `moment` (time.monotonic), or None when none comes within timeout."""
        deadline = time.monotonic() + timeout
        with self.cond:
            while self.taken < moment:
                self.want = moment if self.want is None else min(self.want, moment)
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self.cond.wait(left)
            return self.frame

    def stop(self) -> None:
        self.running = False
        self.thread.join(2.0)


class Camera:
    """A webcam by index, read on its own thread, or a still image by path."""

    def __init__(self, source: str):
        self.source = source
        self.still = None if source.isdigit() else cv2.imread(source)
        if self.still is None and not source.isdigit():
            raise FileNotFoundError(f"cannot read image {source}")
        self.cap = cv2.VideoCapture(int(source)) if source.isdigit() else None
        if self.cap is not None:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
            if not self.cap.isOpened():
                raise RuntimeError(f"cannot open camera {source}")
            lock_focus(self.cap, source)
        self.reader = FrameReader(self.cap) if self.cap is not None else None

    def read(self, after: float | None = None) -> np.ndarray | None:
        """A picture taken after `after` (time.monotonic, default now), or None when the webcam gives none in time."""
        if self.reader is None:
            return self.still
        return self.reader.after(time.monotonic() if after is None else after, READ_TIMEOUT_S)

    def close(self) -> None:
        if self.reader is not None:
            self.reader.stop()
            self.cap.release()


def lock_focus(cap, source: str) -> None:
    """Turns autofocus off and sets every webcam to the same fixed focus, or warns when the driver refuses."""
    off = cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
    fixed = cap.set(cv2.CAP_PROP_FOCUS, FOCUS)
    if not (off and fixed):
        print(
            f"Warning: camera {source} focus is unlocked; the driver ignored the autofocus and focus settings.",
            file=sys.stderr,
        )


def to_jpeg(frame: np.ndarray, width: int = SNAPSHOT_WIDTH) -> bytes:
    h, w = frame.shape[:2]
    small = cv2.resize(
        frame, (width, round(h * width / w)), interpolation=cv2.INTER_AREA
    )
    ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not ok:
        raise RuntimeError("could not encode the picture")
    return buf.tobytes()


class RobotBody:
    def __init__(
        self,
        address: str,
        calibration: Calibration,
        cameras: list,
        picture_dir,
        vision: Vision | None = None,
        timeout_s: float = 30.0,
        setups: list[CameraSetup] | None = None,
    ):
        """`setups` are the camera files of `cameras` in the same order; without them the body cannot see the cup."""
        self.bot = Robot(address, timeout_s=timeout_s)
        self.calibration = calibration
        self.setups = list(setups or [])
        self.arrived_at, self.height = time.monotonic(), 0.0
        self.limits = calibration.limits
        self.cameras = list(cameras)
        self.vision = vision or make_vision(calibration)
        self.picture_dir = Path(picture_dir)
        self.shots: list[dict[str, Path]] = []

    def frames(self) -> list[np.ndarray | None]:
        return [c.read() for c in self.cameras]

    def look(self) -> list[Block]:
        return self.vision([f for f in self.frames() if f is not None])

    def move(self, x, y, height, cup, angle) -> str:
        if not self.limits.allows(x, y, height, angle):
            return "rejected"
        try:
            answer = self.bot.move_to(x, y, height, cup=cup, angle=angle)
            if answer == "arrived":
                self.arrived_at, self.height = time.monotonic(), height
            return answer
        except RobotLinkError:
            try:
                self.bot.set_reg(
                    10, 0
                )  # take the request back if the link still allows it
            except RobotLinkError:
                pass
            return "timeout"

    def cup_seen(self) -> Sighting | None:
        if self.calibration.tool is None or len(self.setups) != len(self.cameras):
            return None
        frames = [c.read(self.arrived_at + SETTLE_S) for c in self.cameras]
        return tool.cup_sighting(frames, self.setups, self.calibration, self.calibration.plate_z + self.height)

    def state(self) -> dict:
        try:
            return {"tool": self.bot.position()}
        except RobotLinkError:
            return {}

    def ready(self) -> str:
        """Empty when the controller can take a move, else what the operator has to fix."""
        try:
            if round(self.bot.get_reg(10)) == 1:
                return "R[10] is 1: a request is still waiting"
            if not self.bot.touch_running():
                return "TOUCH is not running on the controller"
        except RobotLinkError as e:
            return str(e)
        return ""

    def snapshot(self) -> str:
        """Saves one 640 px JPEG per camera and returns the first one's path."""
        self.picture_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%dT%H%M%S%f")
        saved = {}
        for name, frame in zip(CAMERA_NAMES, self.frames()):
            if frame is None:
                continue
            path = self.picture_dir / f"{stamp}-{name}.jpg"
            path.write_bytes(to_jpeg(frame))
            saved[name] = path
        self.shots.append(saved)
        return str(next(iter(saved.values()), ""))

    def images(self) -> dict[str, bytes]:
        return {
            f"{when}-{cam}.jpg": path.read_bytes()
            for when, shot in zip(("before", "after"), self.shots[-2:])
            for cam, path in shot.items()
        }
