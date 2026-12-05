"""The real arm's body: moves through robot_client, checks a limit box first, and sees through up to three webcams.

Alastair passes the controller's address; nothing here holds one.
"""

import math
import sys
import threading
import time
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import replace
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from robot_loop.adapters import block_file
from robot_loop.adapters.robot import cameras as camera_files
from robot_loop.adapters.robot.calibration import Calibration
from robot_loop.adapters.robot.vision import Vision, make_vision
from robot_loop.domain.model import Block
from robot_loop.domain.moves import CUP_GRIP, CUP_OFF
from robot_loop.domain.tool import flange_for

sys.path.insert(
    0, str(Path(__file__).resolve().parents[3] / "vendor/lr_mate_starter/python")
)
from robot_client import MoveResult, Robot, RobotLinkError

CAMERA_NAMES = ("cam_a", "cam_b", "cam_c")
SNAPSHOT_WIDTH = 640
FOCUS = 0  # C920 focus runs from 0 (far) to 255 (near) in steps of 5
COLOUR_LOCK = {  # white balance in K and DirectShow exposure (log2 seconds), at which the bands in vision.py hold
    "cam_a": (4218, -6),
    "cam_b": (3992, -6),
}
TOUCH_WAIT_LINE = 3  # TOUCH2's WAIT R[10]=1 line, where it waits for the next request
REACHED_MM, REACHED_DEG = 1.0, 0.5
SETTLE_S = 0.25  # the arm still shakes this long after arrival
FRESH_TIMEOUT_S = 1.5
LATENCY_S = (
    0.15  # a webcam frame reaches the program up to this long after it was taken
)
FORMAT = ("MJPG", 1920, 1080, 30)  # a C920 at 1080p gives about 5 fps in DirectShow's default YUY2, and 30 in MJPG
IDLE_S = 0.005  # a grab that returns sooner than this didn't wait for a frame, so the thread rests this long


class Shot:
    """A frame asked for from one camera: taken after `after` in time.monotonic() seconds, or None if none came in time."""

    def __init__(self, after: float, frame: np.ndarray | None = None):
        self.after, self.frame, self.done = after, frame, threading.Event()
        if frame is not None:
            self.done.set()

    def wait(self) -> np.ndarray | None:
        self.done.wait(FRESH_TIMEOUT_S + max(0.0, self.after - time.monotonic()))
        return self.frame


class Camera:
    """A webcam by index, read by a thread that keeps the driver's frame queue empty, or a still image by path.

    A named webcam also gets that camera's white balance and exposure from COLOUR_LOCK.
    """

    def __init__(self, source: str, name: str | None = None, capture=None):
        self.source = source
        self.still = None
        self.cap = None
        self.fps: float | None = None
        if capture is None and not source.isdigit():
            self.still = cv2.imread(source)
            if self.still is None:
                raise FileNotFoundError(f"cannot read image {source}")
            return
        self.cap = capture or open_webcam(int(source))
        self.fps = set_format(self.cap, source)
        lock_settings(self.cap, source, name)
        self.lock = threading.Lock()
        self.pending: list[Shot] = []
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
            if time.monotonic() - started < IDLE_S:
                time.sleep(IDLE_S)
            with self.lock:
                due = [s for s in self.pending if started >= s.after + LATENCY_S]
                self.pending = [s for s in self.pending if s not in due]
            if due:
                frame = self.fresh()
                for shot in due:
                    shot.frame = frame
                    shot.done.set()
        self.cap.release()

    def fresh(self) -> np.ndarray | None:
        """The second of two retrieves: DirectShow's grab waits for nothing, and its first retrieve returns the frame it
        has held since the previous retrieve, which can be minutes old; the second waits for a frame that came after."""
        self.cap.retrieve()
        ok, frame = self.cap.retrieve()
        return frame if ok else None

    def request(self, after: float | None = None) -> Shot:
        """Asks for a frame taken after `after`, by default now, without waiting for it."""
        if self.cap is None:
            return Shot(0.0, self.still)
        shot = Shot(time.monotonic() if after is None else after)
        with self.lock:
            self.pending.append(shot)
        return shot

    def read(self, after: float | None = None) -> np.ndarray | None:
        """A frame taken after `after` in time.monotonic() seconds, by default now, or None if none comes in time."""
        return self.request(after).wait()

    def close(self) -> None:
        if self.cap is not None:
            self.running = False
            self.thread.join(timeout=2.0)


def open_webcam(index: int):
    """A webcam with a one-frame queue; Windows needs DirectShow for the focus and colour settings to take."""
    cap = cv2.VideoCapture(
        index, cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY
    )
    if not cap.isOpened():
        raise RuntimeError(f"cannot open camera {index}")
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def set_format(cap, source: str) -> float:
    """Asks for FORMAT, the pixel format before the size as DirectShow needs, warns when the driver grants less, and returns the fps granted."""
    fourcc, width, height, fps = FORMAT
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    code = int(cap.get(cv2.CAP_PROP_FOURCC))
    granted = (
        "".join(chr((code >> 8 * i) & 0xFF) for i in range(4)),
        int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
        int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
        cap.get(cv2.CAP_PROP_FPS),
    )
    print(f"camera {source}: {granted[0]} at {granted[1]}x{granted[2]} and {granted[3]:g} fps", file=sys.stderr)
    if granted[:3] != FORMAT[:3] or granted[3] < fps - 0.5:
        print(
            f"Warning: camera {source} runs {granted[0]!r} at {granted[1]}x{granted[2]} and {granted[3]:g} fps,"
            f" not {fourcc} at {width}x{height} and {fps} fps.",
            file=sys.stderr,
        )
    return granted[3]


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


def held_still(previous: tuple[float, float, float] | None, x: float, y: float, height: float, cup: int) -> bool:
    """Whether a move lowers the gripping cup straight down, or holds it, where the last move left it: the grip and
    the held brick at its let-go height, whose photos are taken at full size before the next move."""
    return (
        cup == CUP_GRIP
        and previous is not None
        and math.dist(previous[:2], (x, y)) < 0.01
        and height <= previous[2]
    )


def timings(took: list[float]) -> str:
    return ", ".join(f"{name} {t:.2f} s" for name, t in zip(CAMERA_NAMES, took))


def to_jpeg(frame: np.ndarray, width: int | None = SNAPSHOT_WIDTH) -> bytes:
    """The frame as a JPEG `width` pixels wide, or at full size when width is None."""
    h, w = frame.shape[:2]
    small = frame if width is None else cv2.resize(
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
    ):
        self.bot = Robot(address, timeout_s=timeout_s)
        self.limits = calibration.limits
        self.cup_offset, self.cup = calibration.cup_offset, calibration.cup
        self.cameras = list(cameras)
        self.setups = tuple(
            camera_files.load(camera_files.path_for(n))
            for n, _ in zip(CAMERA_NAMES, self.cameras)
        )
        self.vision = vision or make_vision(calibration, list(self.setups), block_file.load())
        self.arrived: float | None = None
        self.suction, self.pose_due = CUP_OFF, True  # the cup command of the last move sent
        self.reached: tuple[float, float, float, float] | None = None  # the flange pose of the last move that arrived
        self.last: tuple[float, float, float] | None = None  # the cup's x, y and height after the last move sent
        self.looked: tuple[list[np.ndarray | None] | None, float] = (None, 0.0)  # the last look's frames and when they came
        self.picture_dir = Path(picture_dir)
        self.shots: list[dict[str, Path]] = []
        self.encoder = ThreadPoolExecutor(max_workers=1)
        self.moved: list[Future] = []  # a photo per move since the last snapshot, each {camera: JPEG}
        self.between: list[Future] = []  # the photos of the moves between the last two snapshots

    def close(self) -> None:
        self.encoder.shutdown(wait=True)
        for c in self.cameras:
            c.close()

    def photograph(self, after: float, full: bool = False) -> None:
        """Asks every camera for a frame taken after `after` and encodes it off the caller's thread.

        A full photo is full size, and the call waits for its frames, so the arm holds still until they are taken."""
        shots = [(name, c.request(after)) for name, c in zip(CAMERA_NAMES, self.cameras)]
        width = None if full else SNAPSHOT_WIDTH
        if full:
            for _, shot in shots:
                shot.wait()
        self.moved.append(self.encoder.submit(
            lambda: {name: to_jpeg(frame, width) for name, shot in shots if (frame := shot.wait()) is not None}
        ))

    def frames(self, after: float | None = None) -> tuple[list[np.ndarray | None], list[float]]:
        """Each camera's frame, read from all cameras at once, and how long each read took in seconds."""
        frames: list[np.ndarray | None] = [None] * len(self.cameras)
        took = [0.0] * len(self.cameras)

        def read(i: int, camera) -> None:
            started = time.perf_counter()
            frames[i] = camera.read(after)
            took[i] = time.perf_counter() - started

        readers = [threading.Thread(target=read, args=(i, c)) for i, c in enumerate(self.cameras)]
        for r in readers:
            r.start()
        for r in readers:
            r.join()
        return frames, took

    def look(self) -> list[Block]:
        started = time.monotonic()
        frames, took = self.frames(None if self.arrived is None else self.arrived + SETTLE_S)
        fetched = time.monotonic()
        try:
            seen = self.vision(frames)
            self.looked = (frames, fetched)
            return seen
        finally:
            done = time.monotonic()
            print(f"look: {timings(took)}, vision {done - fetched:.2f} s, total {done - started:.2f} s", file=sys.stderr)

    def move(self, x, y, height, cup, angle) -> str:
        """Sends the flange where the cup tip lands on x and y."""
        self.pose_due, self.suction = cup not in (self.suction, CUP_OFF), cup
        full, self.last = held_still(self.last, x, y, height, cup), (x, y, height)
        x, y = flange_for(x, y, angle, self.cup_offset)
        if not self.limits.allows(x, y, height, angle):
            return "rejected:limits"
        try:
            answer = self.bot.move_to(x, y, height, cup=cup, angle=angle)
            if answer == "timeout" and self.at(x, y, height, angle):
                late = self.moved_to(x, y, height, angle) and self.waiting()
                text = "arrived:late" if late else "timeout:at target"
                phase = getattr(answer, "phase", "")
                answer = MoveResult(text, phase) if phase else text
            if answer.startswith("arrived"):
                self.reached = (x, y, height, angle)
            self.arrived = time.monotonic()
            self.pose_due = self.pose_due or answer != "arrived"
            self.photograph(self.arrived + SETTLE_S, full)
            return answer
        except RobotLinkError:
            self.photograph(time.monotonic())
            try:
                self.bot.set_reg(
                    10, 0
                )  # take the request back if the link still allows it
            except RobotLinkError:
                pass
            self.pose_due = True
            return "timeout"

    def state(self) -> dict:
        """The arm's pose after a move that gripped, let go or didn't arrive, and nothing after any other move."""
        if not self.pose_due:
            return {}
        try:
            tool = self.bot.position()
        except RobotLinkError:
            return {}
        return {"tool": tool} if all(k in tool for k in "xyzwpr") else {}

    def at(self, x: float, y: float, height: float, angle: float) -> bool:
        """Whether the flange stands within 1 mm and 0.5 degrees of the pose a move sent."""
        try:
            pr, pose = self.bot.taught_point(), self.bot.position()
        except RobotLinkError:
            return False
        if not {"x", "y", "z", "r"} <= pose.keys() or not {"z", "r"} <= pr.keys():
            return False
        turn = (pose["r"] - pr["r"] - angle + 180.0) % 360.0 - 180.0
        return math.dist((pose["x"], pose["y"], pose["z"]), (x, y, pr["z"] + height)) <= REACHED_MM and abs(turn) <= REACHED_DEG

    def moved_to(self, x: float, y: float, height: float, angle: float) -> bool:
        """Whether reaching this pose took a move: the last move that arrived ended more than 1 mm or 0.5 degrees away."""
        if self.reached is None:
            return False
        rx, ry, rh, ra = self.reached
        return math.dist((rx, ry, rh), (x, y, height)) > REACHED_MM or abs(ra - angle) > REACHED_DEG

    def waiting(self) -> bool:
        """Whether TOUCH2 is running and waiting at its WAIT R[10]=1 line for the next request."""
        try:
            return self.bot.touch_line() == TOUCH_WAIT_LINE and round(self.bot.get_reg(10)) != 1
        except RobotLinkError:
            return False

    def ready(self) -> str:
        """Empty when the controller can take a move, else what the operator has to fix."""
        try:
            if round(self.bot.get_reg(10)) == 1:
                return "R[10] is 1: a request is still waiting"
            if self.bot.touch_line() != TOUCH_WAIT_LINE:
                return "TOUCH2 is not running and waiting at its WAIT R[10]=1 line"
        except RobotLinkError as e:
            return str(e)
        return ""

    def snapshot(self) -> str:
        """Saves one 640 px JPEG per camera and returns the first one's path."""
        started = time.monotonic()
        self.picture_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%dT%H%M%S%f")
        saved = {}
        frames, at = self.looked
        took = []
        if frames is None or (self.arrived is not None and at < self.arrived):
            frames, took = self.frames()
        for name, frame in zip(CAMERA_NAMES, frames):
            if frame is None:
                continue
            path = self.picture_dir / f"{stamp}-{name}.jpg"
            path.write_bytes(to_jpeg(frame))
            saved[name] = path
        self.shots.append(saved)
        self.between, self.moved = self.moved, []
        frames_from = timings(took) if took else "the last look's frames"
        print(f"snapshot: {frames_from}, total {time.monotonic() - started:.2f} s", file=sys.stderr)
        return str(next(iter(saved.values()), ""))

    def camera_setups(self):
        return tuple(replace(s, fps=c.fps) for s, c in zip(self.setups, self.cameras))

    def images(self) -> dict[str, bytes]:
        """The last two snapshots, and a photo after each move between them named move<NN>-<camera>.jpg from 01."""
        moves = {
            f"move{i:02d}-{cam}.jpg": jpeg
            for i, photo in enumerate(self.between, 1)
            for cam, jpeg in photo.result().items()
        }
        return moves | {
            f"{when}-{cam}.jpg": path.read_bytes()
            for when, shot in zip(("before", "after"), self.shots[-2:])
            for cam, path in shot.items()
        }
