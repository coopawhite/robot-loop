"""One stack step without the arm's motion: the gripped brick is set where the commanded grip offset carries it and released over the tower.

A brick within the stud capture seats on the one below; one further across it is left on the studs. The camera error follows the real arm's measured marker-to-cup bias.
"""

import json
import math
import random
from dataclasses import replace

from robot_loop.adapters.isaac.body import (
    NOISE_MODEL,
    SHEET_X,
    SHEET_Y,
    SimBody,
    seen_angle,
)
from robot_loop.adapters.isaac.touch import SHEET_Z, in_cup_room
from robot_loop.domain import bandit, stack
from robot_loop.domain.judge import judge
from robot_loop.domain.model import Block, Target
from robot_loop.domain.moves import GRIP_PRESS_MM, drop_height, seats, wrist

SPOT_CLEAR_MM = 110.0  # a loose brick's centre stays this far from the stack spot
FREE_JITTER_MM, FREE_JITTER_DEG = 15.0, 15.0
TOWER_JITTER_MM, TOWER_JITTER_DEG = 1.0, 1.0
SETTLE_STEPS = 90


def measured_bias(rng: random.Random, path=NOISE_MODEL) -> tuple[float, float]:
    """A camera error of 8 to 12 mm, within 10 degrees of the mean direction of the measured bias in robot WORLD."""
    parts = json.loads(path.read_text())["servo"]["measured"]["marker_to_cup_bias"]["per_part_stale_corrected"]
    heading = math.atan2(
        sum(p["robot_xy_mean"][1] / p["magnitude_mm"] for p in parts.values()),
        sum(p["robot_xy_mean"][0] / p["magnitude_mm"] for p in parts.values()),
    )
    size, heading = rng.uniform(8.0, 12.0), heading + math.radians(rng.uniform(-10, 10))
    return round(size * math.cos(heading), 2), round(size * math.sin(heading), 2)


def no_bias(rng: random.Random) -> tuple[float, float]:
    return 0.0, 0.0


def camera(name: str, path=NOISE_MODEL):
    """The camera error to draw per episode and the look noise in x and y, in mm: the servo's marker bias, or the look pipeline's offset alone."""
    model = json.loads(path.read_text())
    if name == "servo":
        sigma = model["cube_find"]["randomise"]["per_camera_xy_mm_sigma"]
        return measured_bias, (sigma, sigma)
    if name == "look":
        sigma = model["sheet2robot"]["randomise"]["xy_offset_mm_sigma"]
        return no_bias, (sigma, sigma)
    raise ValueError(f"camera must be servo or look, not {name!r}")


def names_for(order: tuple[str, ...]) -> list[str]:
    """The blocks.json name for each kind in the order, numbering twins from 1."""
    seen: dict[str, int] = {}
    names = []
    for kind in order:
        seen[kind] = seen.get(kind, 0) + 1
        names.append(f"{kind}_{seen[kind]}")
    return names


def loose_pose(rng: random.Random, spot: Target, free: tuple[Target, ...]) -> tuple[float, float, float]:
    """Half the time near a free spot, otherwise anywhere on the sheet clear of the stack spot."""
    if rng.random() < 0.5:
        s = rng.choice(free)
        return (
            s.x + rng.uniform(-FREE_JITTER_MM, FREE_JITTER_MM),
            s.y + rng.uniform(-FREE_JITTER_MM, FREE_JITTER_MM),
            s.angle + rng.uniform(-FREE_JITTER_DEG, FREE_JITTER_DEG),
        )
    while True:
        x, y = rng.uniform(*SHEET_X), rng.uniform(*SHEET_Y)
        if math.dist((x, y), (spot.x, spot.y)) >= SPOT_CLEAR_MM:
            return x, y, rng.uniform(-30, 30) + rng.choice((0.0, 90.0))


class FastStack:
    """Runs one random stack step as a bandit episode on a SimBody."""

    def __init__(
        self, body: SimBody, spot: Target, free: tuple[Target, ...], rng: random.Random, order=stack.ORDER, bias=measured_bias
    ):
        self.body, self.spot, self.free, self.rng, self.order, self.bias = body, spot, free, rng, order, bias
        self.names = names_for(order)

    def landing(self, act, name: str, level: int, bias: tuple[float, float]) -> tuple[float, float, float]:
        """Where a brick from a random loose pose lands at a level when the policy places it, as its centre and yaw."""
        rng, kind = self.rng, self.body.sim.kinds[name]
        x, y, yaw = loose_pose(rng, self.spot, self.free)
        noise = self.body.noise_mm
        seen = Block(
            kind.colour, stack.kind_of(name), x + bias[0] + rng.gauss(0, noise[0]), y + bias[1] + rng.gauss(0, noise[1]),
            seen_angle(kind, yaw), kind.height,
        )
        pick, place = bandit.corrections(act(bandit.observe(seen, level)), seen.angle, self.spot.angle)
        lip = (seen.x + pick.dx, seen.y + pick.dy)
        lx, ly, spin = bandit.carried(
            replace(seen, x=x, y=y), lip, wrist(seen.angle + pick.angle),
            (self.spot.x + place.dx, self.spot.y + place.dy), wrist(self.spot.angle + place.angle),
        )
        return lx, ly, yaw + spin

    def episode(self, act, tower_act=None) -> dict:
        """One step at a random level, on a tower standing where `tower_act`, or else `act`, places the bottom brick."""
        rng, body, kinds = self.rng, self.body, self.body.sim.kinds
        level = rng.randrange(len(self.order))
        bias = self.bias(rng)
        body.camera_error = bias
        target = replace(self.spot, surface=stack.surface(self.order[:level], kinds))
        tower, mover = self.names[:level], self.names[level]
        base = self.landing(tower_act or act, tower[0], 0, bias) if tower else None
        body.set_scene([(mover, *loose_pose(rng, self.spot, self.free))])
        under = None
        for i, name in enumerate(tower):
            x, y = base[0] + rng.gauss(0, TOWER_JITTER_MM), base[1] + rng.gauss(0, TOWER_JITTER_MM)
            yaw = base[2] + rng.gauss(0, TOWER_JITTER_DEG)
            body.place(name, x, y, SHEET_Z + stack.surface(self.order[:i], kinds) + 0.2, yaw)
            under = (x, y, yaw)
        body.on_table = tuple(sorted([mover, *tower]))
        body.settle(30)

        true = body.truth_of(mover)
        _, true_yaw, _ = body.pose(mover)
        seen = replace(
            true,
            x=round(true.x + bias[0] + rng.gauss(0, body.noise_mm[0]), 2),
            y=round(true.y + bias[1] + rng.gauss(0, body.noise_mm[1]), 2),
        )
        height = kinds[mover].height
        obs = bandit.observe(seen, level)
        action = act(obs)
        pick, place = bandit.corrections(action, seen.angle, target.angle)
        lip = (seen.x + pick.dx, seen.y + pick.dy)
        miss = math.dist(lip, (true.x, true.y))
        if in_cup_room((lip[0] - true.x, lip[1] - true.y), true_yaw, kinds[mover]):
            x, y, spin = bandit.carried(
                true,
                lip,
                wrist(seen.angle + pick.angle),
                (target.x + place.dx, target.y + place.dy),
                wrist(target.angle + place.angle),
            )
            let_go = SHEET_Z + target.surface + drop_height(target) + GRIP_PRESS_MM  # the held brick's bottom, as SimBody carries it
            z = max(let_go, body._floor(mover, x, y) + 0.5)
            landed_yaw = true_yaw + spin
            if under is not None and seats(math.dist((x, y), under[:2])):
                x, y, z = under[0], under[1], SHEET_Z + target.surface + 0.2
                landed_yaw = under[2]
            body.place(mover, x, y, z, landed_yaw)
            body.settle(SETTLE_STEPS)
        after = body.look()
        outcome = judge(seen, target, after, height)
        return {
            "obs": obs,
            "action": action,
            "reward": bandit.reward(outcome, bandit.placed_brick(after, seen.kind, target), target, height),
            "outcome": outcome,
            "level": level,
            "kind": seen.kind,
            "bias": bias,
            "grip_miss_mm": round(miss, 2),
            "truth": _brick(body.truth_of(mover)),
        }


def _brick(b: Block) -> list[float]:
    return [b.x, b.y, b.angle, b.top]
