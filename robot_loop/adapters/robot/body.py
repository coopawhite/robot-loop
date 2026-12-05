"""The real arm's body: moves through robot_client, checks a limit box first, and sees through up to three webcams.

Alastair passes the controller's address; nothing here holds one.
"""

import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from robot_loop.adapters.robot import cameras as camera_files
from robot_loop.adapters.robot.calibration import Calibration
from robot_loop.adapters.robot.vision import Vision, make_vision
from robot_loop.domain.model import Block

sys.path.insert(
    0, str(Path(__file__).resolve().parents[3] / "vendor/lr_mate_starter/python")
)
from robot_client import Robot, RobotLinkError

CAMERA_NAMES = ("cam_a", "cam_b", "cam_c")
SNAPSHOT_WIDTH = 640
FOCUS = 0  # the camera files were fitted at this focus; C920 focus runs from 0 (far) to 255 (near) in steps of 5


class Camera:
    """A webcam by index, or a still image by path."""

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

    def read(self) -> np.ndarray | None:
        if self.cap is None:
            return self.still
        for _ in range(3):  # the driver queues old frames
            ok, frame = self.cap.read()
        return frame if ok else None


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


def eyes(count: int) -> list:
    """The lens centre of each camera in WORLD from its camera file, or None where the file is missing."""
    paths = [camera_files.path_for(name) for name in CAMERA_NAMES[:count]]
    return [camera_files.load(p).pose.position if p.exists() else None for p in paths]


class RobotBody:
    def __init__(
        self,
        address: str,
        calibration: Calibration,
        cameras: list,
        picture_dir,
        vision: Vision | None = None,
        timeout_s: float = 30.0,
    ):
        self.bot = Robot(address, timeout_s=timeout_s)
        self.limits = calibration.limits
        self.cameras = list(cameras)
        self.vision = vision or make_vision(calibration, eyes(len(self.cameras)))
        self.picture_dir = Path(picture_dir)
        self.shots: list[dict[str, Path]] = []

    def frames(self) -> list[np.ndarray | None]:
        return [c.read() for c in self.cameras]

    def look(self) -> list[Block]:
        return self.vision(self.frames())

    def move(self, x, y, height, cup, angle) -> str:
        if not self.limits.allows(x, y, height, angle):
            return "rejected"
        try:
            return self.bot.move_to(x, y, height, cup=cup, angle=angle)
        except RobotLinkError:
            try:
                self.bot.set_reg(
                    10, 0
                )  # take the request back if the link still allows it
            except RobotLinkError:
                pass
            return "timeout"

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
