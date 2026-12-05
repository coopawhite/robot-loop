"""Local sorting and reach-and-hold fixtures and their teaching feedback."""

import random
from dataclasses import asdict

from robot_loop.adapters.fake.world import World
from robot_loop.domain.model import Correction, Target
from robot_loop.domain.moves import carry_height, plan
from robot_loop.domain.sorting import ZONES
from robot_loop.domain.teaching_score import score_sort

COLOURS = ("yellow", "khaki")


class Sort:
    def __init__(self, seed, shift):
        rng = random.Random(seed)
        self.goal = rng.randrange(2)  # zone index requested for yellow
        self.world = World(
            [],
            bias=(8, 6) if shift else (0, 0),
            noise_mm=2,
            rng=random.Random(seed + 40000),
        )
        spots = tuple(
            Target(x + rng.uniform(-15, 15), y + rng.uniform(-15, 15))
            for x in (-325, -65)
            for y in (190, 325)
        )
        self.world.scatter(spots, rng)
        self.queue = self.world.seen()
        rng.shuffle(self.queue)
        self.used = [0, 0]
        self.i = 0
        self.grips = []
        self.decisions = []
        self.after = []

    def setup(self):
        return {
            "goal": self.goal,
            "scatter": [asdict(b) for b in self.world.blocks],
            "queue": [asdict(b) for b in self.queue],
        }

    def observe(self, goal):
        return goal, self.queue[self.i].colour, tuple(self.used)

    def actions(self):
        return tuple(i for i, used in enumerate(self.used) if used < 2)

    def act(self, goal, action):
        block = self.queue[self.i]
        self.decisions.append((block.colour, action))
        zone = ZONES[COLOURS[action]]
        target = Target(zone.x, zone.y + (-55, 55)[self.used[action]])
        moves = plan(
            block,
            target,
            block.top,
            Correction(),
            Correction(),
            50,
            carry_height(block, self.queue, 0, block.top),
        )
        held = False
        for x, y, height, cup, _ in moves:
            self.world.arrived(x, y, height, cup)
            held |= self.world.held is not None
        self.grips.append(held)
        self.after = self.world.seen()
        requested = goal if block.colour == "yellow" else 1 - goal
        # Slots are 110 mm apart, so a prior placement cannot earn this step's feedback.
        placed = any(
            b.colour == block.colour
            and abs(b.y - target.y) < 50
            and zone.contains(b, self.world.kinds[b.kind])
            for b in self.after
        )
        self.used[action] += 1
        self.i += 1
        return 1 if requested == action and placed else -1, self.i == len(self.queue)

    def evidence(self):
        return {
            "world": [asdict(b) for b in self.world.blocks],
            "seen": [asdict(b) for b in self.world.seen()],
            "released": self.world.held is None,
            "grips": self.grips,
            "decisions": self.decisions,
        }


class Reach:
    def __init__(self, seed, shift):
        rng = random.Random(seed)
        self.goal = rng.uniform(-20, 20)
        self.x = self.goal + rng.choice((-1, 1)) * rng.uniform(8, 30)
        self.v = rng.uniform(-2, 2)
        self.gain = 0.65 if shift else 1.0
        self.sensor = random.Random(seed + 40000)
        self.observed = self.x + self.sensor.gauss(0, 0.25)
        self.dwell = 0
        self.trace = []

    def setup(self):
        return {
            "goal": self.goal,
            "position": self.x,
            "velocity": self.v,
            "observed": self.observed,
            "gain": self.gain,
        }

    def observe(self, goal):
        return (
            max(-10, min(10, round((goal - self.observed) / 2))),
            round(self.v),
            self.dwell,
        )

    def actions(self):
        return (-1, 0, 1)

    def act(self, goal, action):
        before = abs(goal - self.observed)
        self.v = 0.75 * self.v + self.gain * action
        self.x += self.v
        self.observed = self.x + self.sensor.gauss(0, 0.25)
        after = abs(goal - self.observed)
        inside = after <= 2 and abs(self.v) <= 1
        self.dwell = self.dwell + 1 if inside else 0
        self.trace.append((self.x, self.v, self.observed, action))
        reward = before - after - 0.1 * abs(self.v) + int(inside)
        return reward, self.dwell >= 3 or len(self.trace) == 30

    def evidence(self):
        return {"trace": self.trace}


def score_sorting(goal, evidence):
    return score_sort(goal, evidence, World([]).kinds)
