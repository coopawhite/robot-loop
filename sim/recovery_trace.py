"""Local recovery benchmark over seeded fixed layouts with injected faults."""

import argparse
import json
import math
import random
from dataclasses import replace
from pathlib import Path

from robot_loop.adapters import block_file, local
from robot_loop.adapters.fake.world import World
from robot_loop.adapters.robot import calibration
from robot_loop.application.recovery_benchmark import paired_cycles, summarise
from robot_loop.domain import stack
from robot_loop.domain.moves import CUP_GRIP, CUP_LET_GO, CUP_OFF, STUD_MM

CASES = (
    "clean",
    "pick_bias",
    "drop",
    "aligned",
    "misaligned",
    "tower_loss",
    "rejected",
    "stuck_pick",
)


class TraceBody:
    """An in-memory fake table with a fault at the second stack level."""

    def __init__(self, world, tower, case):
        self.world, self.tower, self.case = world, tower, case
        self.injected = False
        self.moves = []

    def look(self):
        return self.world.seen()

    def move(self, x, y, height, cup, angle):
        self.moves.append((x, y, height, cup, angle))
        spot = self.tower.spot
        at_tower = math.dist((x, y), (spot.x, spot.y)) <= 15
        held = self.world.held
        top_indices = [
            i
            for i, b in enumerate(self.world.blocks)
            if i != held and math.dist((b.x, b.y), (spot.x, spot.y)) <= stack.ON_SPOT_MM
        ]
        tops = [self.world.blocks[i] for i in top_indices]
        base = stack.body_height(self.tower.order[0], self.tower.kinds)
        second = base + stack.body_height(self.tower.order[1], self.tower.kinds)
        level_one = len(tops) == 1 and abs(tops[0].top - base) < 1
        if (
            self.case == "stuck_pick"
            and level_one
            and cup == CUP_GRIP
            and held is None
            and not at_tower
        ):
            return "arrived"
        if (
            self.case == "rejected"
            and level_one
            and cup == CUP_GRIP
            and not at_tower
            and held is None
        ):
            return "rejected"
        if (
            level_one
            and not self.injected
            and held is not None
            and at_tower
            and cup == CUP_LET_GO
        ):
            self.injected = True
            if self.case == "tower_loss":
                b = tops[0]
                self.world.blocks[top_indices[0]] = replace(b, y=b.y + 45)
            if self.case in ("drop", "tower_loss"):
                b = self.world.blocks[held]
                # The spare landing point is clear of the tower and all four fixture spots.
                self.world.blocks[held] = replace(
                    b, x=-185.0, y=333.0, top=self.world.kinds[b.kind].height
                )
                self.world.held = None
                return "arrived"
        self.world.arrived(x, y, height, cup)
        if (
            level_one
            and held is not None
            and at_tower
            and cup == CUP_LET_GO
            and self.case in ("aligned", "misaligned")
        ):
            b = self.world.blocks[held]
            dx = 0 if self.case == "aligned" else 7
            self.world.blocks[held] = replace(
                b, x=spot.x + dx, y=spot.y, top=second + STUD_MM, angle=spot.angle
            )
        elif (
            self.case == "aligned"
            and at_tower
            and cup == CUP_OFF
            and held is None
            and len(tops) == 2
        ):
            top = max(tops, key=lambda b: b.top)
            # The injected fault survives the default push and accepts a fresh approach.
            if (
                top.top > second + 5
                and height == second
                and len(self.moves) >= 2
                and self.moves[-2][2] > top.top + 20
            ):
                self.world.blocks[self.world.blocks.index(top)] = replace(
                    top, top=second
                )
        return "arrived"

    def snapshot(self):
        return ""

    def state(self):
        return {"holding": self.world.held is not None}

    def images(self):
        return {}

    def camera_setups(self):
        return ()


def traces(cycles: int, seed: int) -> dict:
    cal = calibration.load("calibration/robot.json")
    tower = stack.Tower(stack.ORDER, cal.stack, cal.targets, block_file.load())

    def prepare(cycle_seed):
        rng = random.Random(cycle_seed)
        case = rng.choice(CASES)
        theta = rng.uniform(0, 2 * math.pi)
        bias = (
            (11 * math.cos(theta), 11 * math.sin(theta))
            if case == "pick_bias"
            else (0.0, 0.0)
        )
        world = World([], bias=bias, noise_mm=0.0)
        world.scatter(tower.free, rng)
        return TraceBody(world, tower, case), {"case": case, "bias_mm": bias}

    rows = paired_cycles(
        tower,
        local.load_policy("policies/v0.json"),
        cycles,
        seed,
        prepare,
        reseat_supported=True,
    )
    return {
        "seed": seed,
        "cycles": cycles,
        "summary": summarise(rows),
        "by_case": {
            case: summarise(group)
            for case in CASES
            if (group := [row for row in rows if row["inputs"]["case"] == case])
        },
        "rows": rows,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cycles", type=int, default=192)
    parser.add_argument("--seed", type=int, default=151)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.cycles < 1:
        parser.error("--cycles must be positive")
    result = traces(args.cycles, args.seed)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result["summary"], indent=2))


if __name__ == "__main__":
    main()
