"""The fake body: Alastair's pretend controller for moves, and a pretend table for blocks and suction."""

import sys
from dataclasses import asdict
from pathlib import Path

from robot_loop.adapters.fake.world import World, random_block
from robot_loop.domain.model import Target
from robot_loop.domain.tool import flange_for

sys.path.insert(
    0, str(Path(__file__).resolve().parents[3] / "vendor/lr_mate_starter/python")
)
from robot_client import Robot


class FakeBody:
    def __init__(self, world: World, address: str = "127.0.0.1:8080", cup_offset: tuple[float, float] = (0.0, 0.0)):
        self.world, self.cup_offset = world, cup_offset
        self.bot = Robot(address, timeout_s=10.0, poll_s=0.02)

    def look(self):
        return self.world.seen()

    def move(self, x, y, height, cup, angle):
        x, y = flange_for(x, y, angle, self.cup_offset)
        answer = self.bot.move_to(x, y, height, cup=cup, angle=angle)
        if answer == "arrived":
            self.world.arrived(x, y, height, cup, angle)
        elif answer == "timeout":
            self.bot.get("/KCLDO/reset")
        return answer

    def snapshot(self):
        return ""

    def state(self):
        return {"holding": self.world.held is not None}

    def images(self):
        return {}

    def camera_setups(self):
        return ()

    def randomise(self, rng):
        """Puts one random block on the table and returns a random target and the block's true pose."""
        truth = random_block(rng, self.world.kinds)
        self.world.blocks, self.world.held = [truth], None
        return Target(rng.uniform(-330, -80), rng.uniform(540, 640)), asdict(truth)

    def scatter(self, spots: tuple[Target, ...], rng) -> None:
        """Stands every challenge block on its own free spot."""
        self.world.scatter(spots, rng)
