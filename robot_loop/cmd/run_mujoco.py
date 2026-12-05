"""Checks the measured cell in MuJoCo: the URDF poses, then a square of TOUCH moves.

uv run python -m robot_loop.cmd.run_mujoco [--view] [--stack] [--seed 7] [--attempts 1] [--layout anywhere]
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

from robot_loop.adapters.isaac.touch import SHEET_Z, lip_world
from robot_loop.adapters.mujoco.body import MuJoCoBody
from robot_loop.adapters.mujoco.cell import Cell

POSES = Path("sim/expected_poses.json")
SQUARE = [
    (-240.0, 420.0),
    (-140.0, 420.0),
    (-140.0, 520.0),
    (-240.0, 520.0),
    (-240.0, 420.0),
]


def pose_report(cell: Cell) -> list[dict]:
    report = []
    for pose in json.loads(POSES.read_text())["poses"]:
        target = np.array(pose["joints"], dtype=float)
        cell.set_targets(target)
        for _ in range(360):
            cell.step()
        report.append(
            {
                "joint_error_rad": float(np.abs(cell.joints() - target).max()),
                "flange_error_mm": float(
                    np.linalg.norm(cell.frame_m("flange") - pose["flange"]) * 1000
                ),
                "cup_error_mm": float(
                    np.linalg.norm(cell.frame_m("cup_tip") - pose["cup_tip"]) * 1000
                ),
            }
        )
    return report


def tower_errors(body: MuJoCoBody) -> dict:
    """Height, drift and tilt after a D7 on a D7 with a D2 on top, and a D2 beside it, settle."""
    tall = body.cell.kinds["khaki_tall_2x4_1"].height
    laid = {
        "khaki_tall_2x4_1": (-250.0, 420.0, SHEET_Z),
        "khaki_tall_2x4_2": (-250.0, 420.0, SHEET_Z + tall),
        "yellow_2x4_1": (-250.0, 420.0, SHEET_Z + 2 * tall),
        "yellow_2x4_2": (-100.0, 520.0, SHEET_Z),
    }
    for name, (x, y, z) in laid.items():
        body.place(name, x, y, z + 1.0, 0.0)
    body.settle(240)
    report = {}
    for name, (x, y, z) in laid.items():
        bottom, _, tilt = body.pose(name)
        report[name] = {
            "drift_mm": float(np.linalg.norm(bottom[:2] - (x, y))),
            "height_error_mm": float(bottom[2] - z),
            "tilt_deg": float(tilt),
        }
    return report


def _sight(body: MuJoCoBody, seed: int):
    """The batch's random stream, with the real arm's camera and its look noise on the body."""
    import random

    from robot_loop.adapters.isaac.body import landing_scatter, real_camera

    body.see()
    body.rng = random.Random(seed + 1)
    rng = random.Random(seed)
    body.camera_error, body.noise_mm = real_camera(rng)
    body.land_bias_mm, body.land_sigma_mm = landing_scatter()
    return rng


def _scene(body: MuJoCoBody, tower, rng, layout: str, areas):
    """One cycle's brick poses, light and camera nudge. The same rng draws the same cycle for every policy."""
    from robot_loop.domain import cell

    if layout == "fixed":
        names = sorted(body.cell.kinds)
        chosen = rng.sample(list(tower.free), len(names))
        bricks = [
            (name, spot.x, spot.y, spot.angle) for name, spot in zip(names, chosen)
        ]
    else:
        sizes = {
            name: body.cell.kinds[name].footprint for name in sorted(body.cell.kinds)
        }
        bricks = cell.layout(layout, sizes, tower.free, tower.spot, areas, rng)
    from robot_loop.adapters.mujoco.cell import LIGHT

    light = rng.uniform(*LIGHT)
    shift = tuple(rng.uniform(-10, 10) for _ in range(3))
    turn = tuple(rng.uniform(-1, 1) for _ in range(3))
    return bricks, light, shift, turn


def _show(body: MuJoCoBody, scene, look_seed: int) -> None:
    """Stands that cycle. Its looks and landings use their own stream, so an earlier miss does not move the next one."""
    import random

    bricks, light, shift, turn = scene
    body.rng = random.Random(look_seed)
    body.set_scene(bricks)
    body.light = light
    body.camera_shift = shift
    body.camera_turn = turn
    body._apply_scene()


def _policy(path: str):
    from robot_loop.adapters import local
    from robot_loop.domain.policy import Policy

    if not path:
        return Policy(version=0)
    return local.load_policy(path)


def _stacks(
    body: MuJoCoBody,
    seed: int,
    attempts: int,
    layout: str,
    policy=None,
    explore_mm: float = 0.0,
    episodes: list | None = None,
) -> int:
    """Stack runs through the same loop as the arm. Returns 0 when every tower is built."""
    from robot_loop.adapters import block_file
    from robot_loop.adapters.mujoco.body import ViewerClosed
    from robot_loop.adapters.robot import calibration
    from robot_loop.application.stack_run import run_cycles, stack_run
    from robot_loop.domain import stack
    from robot_loop.domain.policy import Policy

    policy = policy or Policy(version=0)
    kept = episodes if episodes is not None else []

    def publish(t):
        kept.append(t.episode)

    cal = calibration.load("calibration/robot.json")
    tower = stack.Tower(
        stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park
    )
    rng = _sight(body, seed)
    sheet = tuple(
        cal.to_world(x, y) for x, y in ((0, 0), (420, 0), (420, 297), (0, 297))
    )
    (x0, x1), (y0, y1) = cal.limits.x, cal.limits.y
    areas = (sheet, ((x0, y0), (x1, y0), (x1, y1), (x0, y1)))
    scenes = [_scene(body, tower, rng, layout, areas) for _ in range(attempts)]
    print(f"cameras rendered  seed {seed}  policy v{policy.version}  layout {layout}")
    try:
        if attempts == 1:
            _show(body, scenes[0], seed + 1)
            _steps, placed, why = stack_run(
                body,
                policy,
                tower,
                "stack",
                (),
                "mujoco",
                publish,
                rng,
                explore_mm,
                truth=body.truth,
            )
            print("tower built" if placed == stack.ORDER else f"stopped: {why}")
            return 0 if placed == stack.ORDER else 1

        ran = []
        for i, scene in enumerate(scenes):
            look_seed = seed + 1 + i

            def reset(why: str, scene=scene, look_seed=look_seed) -> bool:
                print(f"  reset: {why}", flush=True)
                _show(body, scene, look_seed)
                return True

            _show(body, scene, look_seed)
            ran += run_cycles(
                body,
                policy,
                tower,
                1,
                "mujoco",
                publish,
                rng,
                reset,
                explore_mm,
                truth=body.truth,
            )
        by_level = {level: [0, 0] for level in range(len(stack.ORDER))}
        towers = {}
        for ep in ran:
            if ep.task != "stack":
                continue
            by_level[ep.level][1] += 1
            if ep.outcome == "placed":
                by_level[ep.level][0] += 1
                towers.setdefault(ep.stack_id, set()).add(ep.level)
        built = sum(len(levels) == len(stack.ORDER) for levels in towers.values())
        print(" ".join(f"L{level} {ok}/{n}" for level, (ok, n) in by_level.items()))
        print(f"{built} of {attempts} towers, {len(ran)} steps")
    except ViewerClosed:
        print("stopped: window closed")
        return 1
    return 0


def _playable() -> None:
    """Restarts under mjpython on macOS, where the passive viewer has to own the main thread."""
    import mujoco.viewer

    if sys.platform != "darwin" or mujoco.viewer._MJPYTHON is not None:
        return
    lib = str(Path(sys.base_prefix) / "lib")
    # uv's Python has no rpath to libpython, so mjpython only starts with that directory on the fallback path.
    fallback = os.environ.get("DYLD_FALLBACK_LIBRARY_PATH")
    os.environ["DYLD_FALLBACK_LIBRARY_PATH"] = (
        lib if not fallback else f"{lib}:{fallback}"
    )
    mjpython = Path(sys.executable).with_name("mjpython")
    os.execv(
        mjpython,
        [str(mjpython), "-m", "robot_loop.cmd.run_mujoco", *sys.argv[1:]],
    )


def _aim(viewer, body: MuJoCoBody) -> None:
    """Points the free camera at the stack spot."""
    import mujoco

    centre = body.cell.origin + np.array([-0.19, 0.42, -0.15])
    with viewer.lock():
        cam = viewer.cam
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = centre
        cam.distance = 1.4
        cam.azimuth = 135.0
        cam.elevation = -25.0


def stack_attempt(
    speed: float,
    view: bool = False,
    seed: int = 7,
    attempts: int = 1,
    layout: str = "anywhere",
    policy: str = "",
    explore_mm: float = 0.0,
) -> int:
    """Stack runs. With a view, the window plays them and stays open until closed."""
    body = MuJoCoBody(speed=speed)
    chosen = _policy(policy)
    if not view:
        return _stacks(body, seed, attempts, layout, chosen, explore_mm)
    import mujoco.viewer

    with mujoco.viewer.launch_passive(body.cell.model, body.cell.data) as viewer:
        _aim(viewer, body)
        body.watch(viewer)
        code = _stacks(body, seed, attempts, layout, chosen, explore_mm)
        while viewer.is_running():
            viewer.sync()
            time.sleep(1 / 30)
        return code


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--view",
        action="store_true",
        help="open the MuJoCo window. With --stack it plays the attempt; otherwise it shows the finished pose",
    )
    ap.add_argument("--speed", type=float, default=5.0)
    ap.add_argument(
        "--stack",
        action="store_true",
        help="build towers from a new spot on the sheet each cycle, with policy v0",
    )
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--attempts", type=int, default=1)
    ap.add_argument("--policy", default="", help="a policy file; omit it for version 0")
    ap.add_argument("--explore", type=float, default=0.0, help="random pick poke in mm")
    ap.add_argument(
        "--layout",
        choices=("fixed", "jittered", "anywhere"),
        default="anywhere",
        help="where each cycle's bricks start: anywhere on the sheet, within 20 mm of the free spots, or on them",
    )
    a = ap.parse_args()
    if a.stack:
        if a.view:
            _playable()
        raise SystemExit(
            stack_attempt(
                a.speed,
                a.view,
                a.seed,
                a.attempts,
                a.layout,
                a.policy,
                a.explore,
            )
        )

    cell = Cell()
    failed = False
    for i, row in enumerate(pose_report(cell)):
        ok = (
            row["joint_error_rad"] < 0.01
            and row["flange_error_mm"] < 1
            and row["cup_error_mm"] < 1
        )
        failed |= not ok
        print(
            f"pose {i}  joint {row['joint_error_rad']:.5f} rad  "
            f"flange {row['flange_error_mm']:.3f} mm  cup {row['cup_error_mm']:.3f} mm"
        )
    plate_z = float(cell.frame_m("plate")[2] * 1000)
    plate_ok = abs(plate_z + 330) < 1
    failed |= not plate_ok
    print(f"plate top  WORLD Z {plate_z:.2f} mm")

    body = MuJoCoBody(cell, speed=a.speed)
    start = SQUARE[0]
    answers = [body.move(*start, 100.0, 0, 0)]
    before = body.cup_tip_mm()
    answers += [body.move(x, y, 100.0, 0, 0) for x, y in SQUARE[1:]]
    drift = float(np.linalg.norm(body.cup_tip_mm() - before))
    error = float(np.linalg.norm(body.cup_tip_mm() - lip_world(*start, 100.0)))
    outside = body.move(200.0, 420.0, 100.0, 0, 0)
    unreachable = body.move(-505.0, 695.0, 300.0, 0, 0)
    square_ok = all(x == "arrived" for x in answers) and drift < 1 and error < 1
    failed |= not square_ok or outside != "rejected" or unreachable != "timeout"
    print(
        f"square  {drift:.3f} mm drift  {error:.3f} mm from target  "
        f"outside {outside}  unreachable {unreachable}"
    )

    tower = MuJoCoBody(speed=a.speed)
    for name, row in tower_errors(tower).items():
        ok = (
            row["drift_mm"] < 1
            and abs(row["height_error_mm"]) < 1
            and row["tilt_deg"] < 2
        )
        failed |= not ok
        print(
            f"brick {name}  drift {row['drift_mm']:.2f} mm  "
            f"height {row['height_error_mm']:.2f} mm  tilt {row['tilt_deg']:.2f} deg"
        )
    if a.view:
        import mujoco.viewer

        mujoco.viewer.launch(cell.model, cell.data)
    raise SystemExit(1 if failed else 0)


if __name__ == "__main__":
    main()
