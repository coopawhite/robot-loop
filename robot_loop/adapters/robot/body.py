"""The real arm's body: moves through robot_client after the limit box and the collision guard pass, and sees through up to three webcams.

Alastair passes the controller's address; nothing here holds one.
"""

import re
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from robot_loop.adapters import block_file
from robot_loop.adapters.robot import cameras as camera_files
from robot_loop.adapters.robot import cell as cell_file
from robot_loop.adapters.robot.calibration import Calibration
from robot_loop.adapters.robot.vision import Vision, make_vision
from robot_loop.domain import collision
from robot_loop.domain.model import Block
from robot_loop.domain.moves import CUP_GRIP

sys.path.insert(
    0, str(Path(__file__).resolve().parents[3] / "vendor/lr_mate_starter/python")
)
from robot_client import Robot, RobotLinkError

CAMERA_NAMES = ("cam_a", "cam_b", "cam_c")
SNAPSHOT_WIDTH = 640
FOCUS = 0  # C920 focus runs from 0 (far) to 255 (near) in steps of 5
COLOUR_LOCK = {  # white balance in K and DirectShow exposure (log2 seconds), at which the bands in vision.py hold
    "cam_a": (4218, -6),
    "cam_b": (3992, -6),
}
SETTLE_S = 0.25  # the arm still shakes, and the Windows driver still serves older frames, this long after arrival
FRESH_TIMEOUT_S = 1.5
LATENCY_S = (
    0.15  # a webcam frame reaches the program up to this long after it was taken
)
WAITED_S = 0.01  # a grab that returns sooner took a frame the driver already held
TAUGHT = re.compile(r"\[\s*1\s*,\s*21\s*\](.*?)(?=\[\s*1\s*,\s*\d+\s*\]|$)", re.DOTALL)
CONFIG = re.compile(r"config\s*:\s*'?\s*([NF])\s*([UD])\s*([TB])", re.IGNORECASE)
CURPOS, POSREG = "/KCL/show curpos", "/MD/POSREG.VA"
PRETEND = ("127.", "localhost")  # fake_robot.py, whose position page shows no configuration


class Camera:
    """A webcam by index, read by a thread that keeps the driver's frame queue empty, or a still image by path.

    A named webcam also gets that camera's white balance and exposure from COLOUR_LOCK.
    """

    def __init__(self, source: str, name: str | None = None, capture=None):
        self.source = source
        self.still = None
        self.cap = None
        if capture is None and not source.isdigit():
            self.still = cv2.imread(source)
            if self.still is None:
                raise FileNotFoundError(f"cannot read image {source}")
            return
        self.cap = capture or open_webcam(int(source))
        lock_settings(self.cap, source, name)
        self.ready = threading.Condition()
        self.wanted: float | None = None
        self.frame: np.ndarray | None = None
        self.running = True
        self.thread = threading.Thread(target=self.keep_grabbing, daemon=True)
        self.thread.start()

    def keep_grabbing(self) -> None:
        """Grabs until closed, then releases the capture, so nothing releases it during a grab."""
        while self.running:
            started = time.monotonic()
            if not self.cap.grab():
                time.sleep(0.01)
                continue
            waited = time.monotonic() - started >= WAITED_S
            with self.ready:
                if (
                    self.wanted is not None
                    and waited
                    and started >= self.wanted + LATENCY_S
                ):
                    ok, frame = self.cap.retrieve()
                    self.frame, self.wanted = (frame if ok else None), None
                    self.ready.notify_all()
        self.cap.release()

    def read(self, after: float | None = None) -> np.ndarray | None:
        """A frame taken after `after` in time.monotonic() seconds, by default now, or None if none comes in time.

        It comes from a grab that waited for a new frame and started LATENCY_S after `after`.
        """
        if self.cap is None:
            return self.still
        with self.ready:
            self.frame = None
            self.wanted = time.monotonic() if after is None else after
            wait = FRESH_TIMEOUT_S + max(0.0, self.wanted - time.monotonic())
            if not self.ready.wait_for(lambda: self.wanted is None, wait):
                self.wanted = None
            return self.frame

    def close(self) -> None:
        if self.cap is not None:
            self.running = False
            self.thread.join(timeout=2.0)


def open_webcam(index: int):
    """A C920 at full HD with a one-frame queue; Windows needs DirectShow for the focus and colour settings to take."""
    cap = cv2.VideoCapture(
        index, cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY
    )
    if not cap.isOpened():
        raise RuntimeError(f"cannot open camera {index}")
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    return cap


def lock_settings(cap, source: str, name: str | None) -> None:
    """Fixes focus on a webcam, and white balance and exposure on one named in COLOUR_LOCK, or warns when the driver refuses one."""
    settings = {
        "autofocus": (cv2.CAP_PROP_AUTOFOCUS, 0),
        "focus": (cv2.CAP_PROP_FOCUS, FOCUS),
    }
    if name is not None and name not in COLOUR_LOCK:
        print(
            f"Warning: {name} has no colour lock, so its white balance and exposure are left on auto.",
            file=sys.stderr,
        )
    if name in COLOUR_LOCK:
        white_balance, exposure = COLOUR_LOCK[name]
        settings |= {
            "auto white balance": (cv2.CAP_PROP_AUTO_WB, 0),
            "white balance": (cv2.CAP_PROP_WB_TEMPERATURE, white_balance),
            "auto exposure": (cv2.CAP_PROP_AUTO_EXPOSURE, 0.25),  # 0.25 is manual
            "exposure": (cv2.CAP_PROP_EXPOSURE, exposure),
            "gain": (cv2.CAP_PROP_GAIN, 0),
        }
    refused = [n for n, (prop, value) in settings.items() if not cap.set(prop, value)]
    if refused:
        print(
            f"Warning: camera {source} ignored the {', '.join(refused)} setting.",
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


def page_pose(text: str) -> dict:
    """The first X, Y, Z, W, P and R on a controller position page, and its configuration letters such as NUT, or ''."""
    values = {}
    for k, v in re.findall(r"\b([XYZWPR])\s*:\s*(-?[\d.]+)", text):
        values.setdefault(k.lower(), float(v))
    if len(values) < 6:
        raise ValueError("the page does not show a whole position")
    config = CONFIG.search(text)
    return {**values, "config": "".join(config.groups()).upper() if config else ""}


def taught_point(text: str) -> dict:
    """PR[21] from the controller's /MD/POSREG.VA page."""
    m = TAUGHT.search(text)
    if not m:
        raise ValueError("PR[21] is not on the position register page")
    return page_pose(m.group(1))


class RobotBody:
    """Every move passes the limit box and the collision guard before the controller hears of it.

    The guard counts the tallest brick in the cup from start-up, and after any grip or let-go that did not surely arrive, until a move lets go."""

    def __init__(
        self,
        address: str,
        calibration: Calibration,
        cameras: list,
        picture_dir,
        vision: Vision | None = None,
        timeout_s: float = 30.0,
        cell: collision.Cell | None = None,
    ):
        self.bot = Robot(address, timeout_s=timeout_s)
        self.pretend = address.startswith(PRETEND)
        self.limits = calibration.limits
        self.cameras = list(cameras)
        kinds = block_file.load()
        self.vision = vision or make_vision(
            calibration,
            [
                camera_files.load(camera_files.path_for(n))
                for n, _ in zip(CAMERA_NAMES, self.cameras)
            ],
            kinds,
        )
        self.cell = cell or cell_file.load()
        if self.cell.unmeasured:
            print(f"Warning: the collision guard uses placeholders for the {', '.join(self.cell.unmeasured)}.", file=sys.stderr)
        tallest = max(kinds.values(), key=lambda k: k.height)
        self.held = (max(tallest.footprint), min(tallest.footprint), tallest.height)
        self.pose: tuple[float, float, float, float] | None = None
        self.holding = True
        self.arrived: float | None = None
        self.picture_dir = Path(picture_dir)
        self.shots: list[dict[str, Path]] = []

    def close(self) -> None:
        for c in self.cameras:
            c.close()

    def frames(self, after: float | None = None) -> list[np.ndarray | None]:
        return [c.read(after) for c in self.cameras]

    def look(self) -> list[Block]:
        return self.vision(
            self.frames(None if self.arrived is None else self.arrived + SETTLE_S)
        )

    def where(self) -> tuple[tuple[float, float, float, float] | None, str]:
        """The cup's pose as TOUCH2 takes it and '', or None and why the guard cannot trust where the arm is.

        It is the last move that arrived, or else read from the controller against PR[21], both straight down in the taught configuration."""
        if self.pose is None:
            try:
                now, taught = page_pose(self.bot.get(CURPOS)), taught_point(self.bot.get(POSREG))
            except (RobotLinkError, ValueError) as e:
                return None, f"the arm's position could not be read ({e}), so the guard cannot check the move"
            if why := collision.outside_model(taught["w"], taught["p"], taught["config"]):
                return None, f"PR[21] is outside the guard's model: {why}"
            unreported = collision.TAUGHT_CONFIG if self.pretend else ""
            if why := collision.outside_model(now["w"], now["p"], now["config"] or unreported):
                return None, f"the arm's position is outside the guard's model: {why}"
            turn = (now["r"] - taught["r"] + 180.0) % 360.0 - 180.0
            self.pose = (now["x"], now["y"], now["z"] - taught["z"], turn)
        return self.pose, ""

    def refusal(self, moves: list[tuple]) -> str:
        """Why the moves (x, y, height, cup, angle), from where the cup is now, must not run, or ''."""
        start, why = self.where()
        if start is None:
            return why
        return "; ".join(collision.check_moves(self.cell, start, self.holding, moves, self.held).reasons)

    def lost(self, cup: int) -> None:
        """A move that may have run without arriving: where the arm is is unknown, and a grip may have taken a brick."""
        self.pose, self.holding = None, self.holding or cup == CUP_GRIP

    def move(self, x, y, height, cup, angle) -> str:
        if not self.limits.allows(x, y, height, angle):
            return "rejected"
        if why := self.refusal([(x, y, height, cup, angle)]):
            print(f"Refused before moving: {why}", file=sys.stderr)
            return "rejected"
        try:
            answer = self.bot.move_to(x, y, height, cup=cup, angle=angle)
            self.arrived = time.monotonic()
            if answer == "arrived":
                self.pose, self.holding = (x, y, height, angle), cup == CUP_GRIP
            elif answer == "timeout":
                self.lost(cup)
            return answer
        except RobotLinkError:
            self.lost(cup)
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
