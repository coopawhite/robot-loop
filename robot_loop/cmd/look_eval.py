"""Scores the real vision on rendered pictures of random tables: how far what it reports is from the true blocks.

uv run python -m robot_loop.cmd.look_eval [--scenes 20] [--moved-mm 0] [--noise 3] [--light 1] [--seed 1] [--save noise.json]
"""

import argparse
import json
import random
import time
from dataclasses import replace
from pathlib import Path

from robot_loop.adapters import block_file
from robot_loop.adapters.fake.camera import make_eyes
from robot_loop.adapters.fake.world import World
from robot_loop.adapters.robot import calibration, cameras
from robot_loop.adapters.robot.body import CAMERA_NAMES
from robot_loop.domain import perception, stack

RADIUS_MM = 40.0


def stacked(world: World, spot, rng: random.Random) -> None:
    """Moves the first few blocks of the stack order onto the stack spot, each seated on the one below."""
    top = 0.0
    for kind in stack.ORDER[: rng.randint(0, len(stack.ORDER))]:
        i = next(
            i
            for i, b in enumerate(world.blocks)
            if b.kind == kind and (b.x, b.y) != (spot.x, spot.y)
        )
        top += world.kinds[kind].height
        world.blocks[i] = replace(
            world.blocks[i], x=spot.x, y=spot.y, angle=spot.angle, top=top
        )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calibration", type=Path, default=Path("calibration/robot.json"))
    ap.add_argument("--scenes", type=int, default=20)
    ap.add_argument(
        "--moved-mm",
        type=float,
        default=0.0,
        help="how far each camera has moved from its camera file",
    )
    ap.add_argument(
        "--noise", type=float, default=3.0, help="sensor noise in grey levels"
    )
    ap.add_argument(
        "--light",
        type=float,
        default=1.0,
        help="brightness against what the colour bands were measured under",
    )
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--save", type=Path, help="a JSON file to write each kind's measured noise to, for run_fake --vision-noise")
    a = ap.parse_args()

    rng = random.Random(a.seed)
    cal = calibration.load(a.calibration)
    kinds = block_file.load()
    setups = [
        cameras.load(cameras.path_for(n))
        for n in CAMERA_NAMES
        if cameras.path_for(n).exists()
    ]
    eyes = make_eyes(cal, setups, kinds, rng, a.moved_mm, a.noise, a.light)
    world = World(blocks=[], rng=rng)
    free = tuple(t for t in cal.targets if (t.x, t.y) != (cal.stack.x, cal.stack.y))

    sightings, extras, seconds = [], [], 0.0
    for _ in range(a.scenes):
        world.scatter(free, rng)
        stacked(world, cal.stack, rng)
        truth = [world.blocks[i] for i in world.visible()]
        started = time.monotonic()
        seen = eyes(world.blocks)
        seconds += time.monotonic() - started
        s, e = perception.match(truth, seen, RADIUS_MM)
        sightings += s
        extras += e

    print(
        f"{a.scenes} scenes, cameras moved {a.moved_mm:g} mm, noise {a.noise:g}, light {a.light:g}, {seconds / a.scenes:.1f} s a look"
    )
    print(
        f"{'kind':<16}{'found':>6}{'missed':>7}{'extra':>6}{'bias x,y mm':>14}{'xy rms':>8}{'xy max':>8}{'top max':>8}{'yaw max':>8}"
    )
    errors = perception.summarise(sightings, extras)
    for r in errors:
        bias = f"{r.bias[0]:+.1f},{r.bias[1]:+.1f}"
        print(
            f"{r.kind:<16}{r.found:>6}{r.missed:>7}{r.extra:>6}{bias:>14}"
            f"{r.xy_rms:>8.1f}{r.xy_max:>8.1f}{r.top_max:>8.1f}{r.angle_max:>8.1f}"
        )

    if a.save:
        noise = {e.kind: perception.noise_of(e) for e in errors}
        a.save.write_text(json.dumps(perception.to_dict(noise), indent=2) + "\n")
        print(f"wrote {a.save}")


if __name__ == "__main__":
    main()
