"""One stack step without the arm's motion: the gripped brick is set where the commanded grip offset carries it and released over the tower.

Isaac Sim's physics decides whether it seats. The camera error follows the real arm's measured marker-to-cup bias.
"""

import json
import math
import random
from dataclasses import replace

from robot_loop.adapters.isaac.body import NOISE_MODEL, SimBody
from robot_loop.adapters.isaac.touch import SHEET_Z
from robot_loop.domain import bandit, stack
from robot_loop.domain.judge import judge
from robot_loop.domain.model import Block, Target
from robot_loop.domain.moves import GRIP_PRESS_MM, wrist

LOOSE_X, LOOSE_Y = (
    (-250.0, -40.0),
    (440.0, 528.0),
)  # sheet centres clear of the stack spot
TOWER_JITTER_MM, TOWER_JITTER_DEG = 1.0, 1.0
SETTLE_STEPS = 90


def measured_bias(rng: random.Random, path=NOISE_MODEL) -> tuple[float, float]:
    """A camera error of 8 to 12 mm, within 10 degrees of the mean direction of the measured bias in robot WORLD."""
    parts = json.loads(path.read_text())["servo"]["measured"]["marker_to_cup_bias"][
        "per_part_stale_corrected"
    ]
    heading = math.atan2(
        sum(p["robot_xy_mean"][1] / p["magnitude_mm"] for p in parts.values()),
        sum(p["robot_xy_mean"][0] / p["magnitude_mm"] for p in parts.values()),
    )
    size, heading = rng.uniform(8.0, 12.0), heading + math.radians(rng.uniform(-10, 10))
    return round(size * math.cos(heading), 2), round(size * math.sin(heading), 2)


def names_for(order: tuple[str, ...]) -> list[str]:
    """The blocks.json name for each kind in the order, numbering twins from 1."""
    seen: dict[str, int] = {}
    names = []
    for kind in order:
        seen[kind] = seen.get(kind, 0) + 1
        names.append(f"{kind}_{seen[kind]}")
    return names


class FastStack:
    """Runs one random stack step as a bandit episode on a SimBody."""

    def __init__(
        self, body: SimBody, spot: Target, rng: random.Random, order=stack.ORDER
    ):
        self.body, self.spot, self.rng, self.order = body, spot, rng, order
        self.names = names_for(order)

    def episode(self, act) -> dict:
        rng, body, kinds = self.rng, self.body, self.body.sim.kinds
        level = rng.randrange(len(self.order))
        bias = measured_bias(rng)
        body.camera_error = bias
        surface = stack.surface(self.order[:level], kinds)
        tower = self.names[:level]
        mover = self.names[level]
        cx, cy = (
            self.spot.x - bias[0],
            self.spot.y - bias[1],
        )  # where the cameras see the spot
        bricks = [
            (
                name,
                cx + rng.gauss(0, TOWER_JITTER_MM),
                cy + rng.gauss(0, TOWER_JITTER_MM),
                rng.gauss(0, TOWER_JITTER_DEG),
            )
            for name in tower
        ]
        angle = rng.uniform(-30, 30) + rng.choice((0.0, 90.0))
        body.set_scene([(mover, rng.uniform(*LOOSE_X), rng.uniform(*LOOSE_Y), angle)])
        for i, (name, x, y, a) in enumerate(bricks):
            body.place(
                name, x, y, SHEET_Z + stack.surface(self.order[:i], kinds) + 0.2, a
            )
        body.on_table = tuple(sorted([mover, *tower]))
        body.settle(30)

        true = body.truth_of(mover)
        _, true_yaw, _ = body.pose(mover)
        seen = replace(
            true,
            x=round(true.x + bias[0] + rng.gauss(0, body.noise_mm), 2),
            y=round(true.y + bias[1] + rng.gauss(0, body.noise_mm), 2),
            angle=round(true.angle + rng.gauss(0, 3.0), 2),
        )
        target = replace(self.spot, surface=surface)
        height = kinds[mover].height
        obs = bandit.observe(seen, level)
        action = act(obs)
        pick, place = bandit.corrections(action, seen.angle, target.angle)
        lip = (seen.x + pick.dx, seen.y + pick.dy)
        miss = math.dist(lip, (true.x, true.y))
        if miss <= kinds[mover].cup_room:
            x, y, spin = bandit.carried(
                true,
                lip,
                wrist(seen.angle + pick.angle),
                (target.x + place.dx, target.y + place.dy),
                wrist(target.angle + place.angle),
            )
            bottom = max(
                SHEET_Z + surface + GRIP_PRESS_MM - place.press,
                body._floor(mover, x, y) + 0.5,
            )
            body.place(mover, x, y, bottom, true_yaw + spin)
            body.settle(SETTLE_STEPS)
        after = body.look()
        outcome = judge(seen, target, after, height)
        return {
            "obs": obs,
            "action": action,
            "reward": bandit.reward(
                outcome, bandit.nearest(after, seen.kind, target), target, height
            ),
            "outcome": outcome,
            "level": level,
            "kind": seen.kind,
            "bias": bias,
            "grip_miss_mm": round(miss, 2),
            "truth": _brick(body.truth_of(mover)),
        }


def _brick(b: Block) -> list[float]:
    return [b.x, b.y, b.angle, b.top]
