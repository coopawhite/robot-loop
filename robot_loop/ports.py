"""What the application needs from the outside world: a body to move, and places to publish and read attempts."""

from typing import Protocol

from robot_loop.domain.camera import CameraSetup
from robot_loop.domain.model import Block, Episode, Review, Target


class NoSheet(Exception):
    """A camera gave no picture, or its picture doesn't show the sheet, so `Body.look` can't see the table."""


class Body(Protocol):
    """An arm with cameras: the real arm, the pretend arm or the simulated arm."""

    def look(self) -> list[Block]:
        """Raises NoSheet when a camera gives no picture of the sheet."""
        ...

    def move(self, x: float, y: float, height: float, cup: int, angle: float) -> str:
        """Answers arrived, rejected or timeout."""
        ...

    def snapshot(self) -> str: ...

    def state(self) -> dict:
        """What the arm reports now, recorded after every move. Any of: tool (x, y, z mm and w, p, r degrees
        in robot WORLD), joints (name and position in radians), holding (bool)."""
        ...

    def images(self) -> dict[str, bytes]:
        """The last two snapshots as JPEGs named before-<camera>.jpg and after-<camera>.jpg."""
        ...

    def camera_setups(self) -> tuple[CameraSetup, ...]:
        """The lens and pose of each camera behind images()."""
        ...


class Scene(Body, Protocol):
    """A body whose table the code can set: the pretend arm and the simulated arm."""

    def randomise(self, rng) -> tuple[Target, dict]:
        """Sets up a fresh random scene and returns a target and the block's true pose."""
        ...


class VisionModel(Protocol):
    """A model that reads a prompt and pictures and answers in text: the coarse VLA."""

    def answer(self, prompt: str, images: dict[str, bytes]) -> str:
        """Raises OSError when the model can't be reached, and ValueError when its reply is not an answer."""
        ...


class TelemetrySink(Protocol):
    def put(self, key: str, body: bytes, content_type: str) -> None: ...


class EpisodeReader(Protocol):
    def episodes(
        self, since: str | None = None, sources: tuple[str, ...] = (), episode_id: str | None = None
    ) -> list[Episode]:
        """The newest label of each attempt started at or after `since` (ISO 8601), from the given sources."""
        ...

    def reviews(self, since: str | None = None) -> list[Review]:
        """The newest model review per failed attempt; empty when the store has none."""
        ...
