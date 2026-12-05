"""LR Mate 200iC/5L cell scenarios on Antioch, driving the simulated arm in robot_loop/adapters/isaac."""

import antioch

CONFIG = antioch.SimulationConfig(
    physics_dt=1 / 120,
    render_dt=1 / 120,
    viewport_updates=False,
    extensions=["isaacsim.asset.importer.urdf"],
)
# The Dockerfile's Kit cache; a session on another engine, GPU or driver finds no match and compiles its shaders
KIT_CACHE = "/opt/kit-cache"


def build(out, speed=1.0, seed=0, full_size=True):
    import random

    import omni.log

    from robot_loop.adapters.isaac.body import SimBody, SimCell

    omni.log.get_log().set_channel_level(
        "omni.physx.plugin", omni.log.Level.ERROR, omni.log.SettingBehavior.OVERRIDE
    )
    return SimBody(SimCell(), out=out, speed=speed, rng=random.Random(seed), full_size=full_size)


@antioch.scenario(tags=["lrmate", "validation"], capture=False, config=CONFIG, kit_cache=KIT_CACHE)
def lrmate_model_check(run: antioch.ScenarioRun) -> None:
    import json
    from pathlib import Path

    import numpy as np
    from PIL import Image

    from robot_loop.adapters.isaac import cell
    from robot_loop.adapters.isaac.kinematics import JOINTS

    body = build("outputs/model-check")
    sim = body.sim
    names = list(sim.robot.dof_names)
    run.add_results({"dof_names": names})
    run.check("six named arm joints", names == JOINTS)

    frames = {
        n: cell.find_prim(sim.stage, n)
        for n in ("fanuc_world", "flange", "cup_tip", "plate", "cam_a_optical")
    }
    missing = [n for n, p in frames.items() if p is None]
    run.check("named frames present", not missing)
    if missing:
        run.add_results({"missing_frames": missing})
        return

    report = []
    for pose in json.loads(Path("sim/expected_poses.json").read_text())["poses"]:
        run.raise_if_cancelled()
        target = np.array(pose["joints"], dtype=float)
        sim.robot.set_dof_position_targets([target])
        for _ in range(360):
            sim.world.step(render=False)
        measured = sim.robot.get_dof_positions().numpy()[0]
        flange = cell.position_in(frames["flange"], frames["fanuc_world"])
        cup = cell.position_in(frames["cup_tip"], frames["fanuc_world"])
        report.append(
            {
                "joints": pose["joints"],
                "joint_error_rad": float(np.abs(measured - target).max()),
                "flange_error_mm": float(
                    np.linalg.norm(np.subtract(flange, pose["flange"])) * 1000
                ),
                "cup_error_mm": float(
                    np.linalg.norm(np.subtract(cup, pose["cup_tip"])) * 1000
                ),
            }
        )
    run.add_results({"poses": report})
    run.check(
        "joints track targets within 0.01 rad",
        all(r["joint_error_rad"] < 0.01 for r in report),
    )
    run.check(
        "flange matches the URDF within 1 mm",
        all(r["flange_error_mm"] < 1 for r in report),
    )
    run.check(
        "cup tip matches the URDF within 1 mm",
        all(r["cup_error_mm"] < 1 for r in report),
    )

    plate_top_mm = cell.position_in(frames["plate"], frames["fanuc_world"])[2] * 1000
    run.add_results({"plate_top_world_z_mm": plate_top_mm})
    run.check("plate top at WORLD Z -330 mm", abs(plate_top_mm + 330) < 1)

    sim.robot.set_dof_position_targets([np.zeros(6)])
    for _ in range(360):
        sim.world.step(render=False)
    path = body.snapshot()
    frame = np.asarray(Image.open(path))
    run.add_results(
        {"camera_frame": list(frame.shape), "camera_std": float(frame.std())}
    )
    run.check(
        "camera view captured",
        frame.shape[:2] == (1080, 1920) and float(frame.std()) > 5,
    )
    run.add_artifact(path, description="The arm at zero pose from camera A")


@antioch.scenario(tags=["lrmate", "validation"], capture=False, config=CONFIG, kit_cache=KIT_CACHE)
def lrmate_cell_check(run: antioch.ScenarioRun) -> None:
    import json
    from pathlib import Path

    import numpy as np

    from robot_loop.adapters.isaac.touch import SHEET_Z

    body = build("outputs/cell-check")
    sim = body.sim

    fk = json.loads(
        Path("vendor/lr_mate_starter/event_2026-12-05/cell/fk_check.json").read_text()
    )
    q = np.radians(fk["solutions"][0]["q_urdf_deg"])
    sim.robot.set_dof_positions([q])
    sim.robot.set_dof_position_targets([q])
    body.settle(60)
    cup = body.cup_tip_mm()
    pr21 = np.array(fk["summary"]["pr21_cup_tip_fk_mm"])
    run.add_result("cup_tip_at_pr21_mm", [round(float(v), 3) for v in cup])
    run.check(
        "cup tip at the PR[21] joints lands on PR[21] within 1 mm",
        np.linalg.norm(cup - pr21) < 1,
        detail=f"{np.linalg.norm(cup - pr21):.3f} mm",
    )

    tall = body.sim.kinds["khaki_tall_2x4_1"].height
    laid = {  # the tower's two joints: a D7 on a D7, and a D2 on top
        "khaki_tall_2x4_1": (-250.0, 420.0, SHEET_Z),
        "khaki_tall_2x4_2": (-250.0, 420.0, SHEET_Z + tall),
        "yellow_2x4_1": (-250.0, 420.0, SHEET_Z + 2 * tall),
        "yellow_2x4_2": (-100.0, 520.0, SHEET_Z),
    }
    body.on_table = tuple(sorted(laid))
    for name, (x, y, z) in laid.items():
        body.place(name, x, y, z + 1.0, 0.0)
    body.settle(240)

    report = {}
    for name, (x, y, z) in laid.items():
        bottom, _, tilt = body.pose(name)
        report[name] = {
            "bottom_mm": [round(float(v), 2) for v in bottom],
            "drift_mm": round(float(np.linalg.norm(bottom[:2] - (x, y))), 2),
            "height_error_mm": round(float(bottom[2] - z), 2),
            "tilt_deg": round(tilt, 2),
        }
    run.add_results({"bricks": report})
    run.check(
        "each brick rests upright within 1 mm of where it was set",
        all(
            r["drift_mm"] < 1 and abs(r["height_error_mm"]) < 1 and r["tilt_deg"] < 2
            for r in report.values()
        ),
    )
    for name, joint in (
        ("khaki_tall_2x4_2", "a D7 on a D7"),
        ("yellow_2x4_1", "a D2 on a D7"),
    ):
        run.check(
            f"{joint} seats on the studs instead of resting on them",
            abs(report[name]["height_error_mm"]) < 1,
            detail=f"{report[name]['height_error_mm']} mm above seated",
        )

    body.snapshot()
    for name, path in body.shots[-1].items():
        run.add_artifact(
            path,
            name=f"cell-{name}.jpg",
            description=f"The four bricks from {name}; compare with cell/validation/overlay_{name[-1].upper()}.jpg",
        )


@antioch.scenario(tags=["lrmate", "validation", "vision"], capture=False, config=CONFIG, kit_cache=KIT_CACHE)
def lrmate_look_check(
    run: antioch.ScenarioRun,
    scenes: int = antioch.param(10, ge=1, le=200, description="Random tables and towers to look at"),
    seed: int = 1,
) -> None:
    """Renders random tables and towers under random light and camera poses, finds the bricks with the real vision, and scores it against the true poses."""
    import json
    import random
    from dataclasses import asdict
    from pathlib import Path

    import cv2

    from robot_loop.adapters.isaac.touch import SHEET_Z
    from robot_loop.adapters.robot import calibration
    from robot_loop.adapters.robot.vision import detect_markers
    from robot_loop.domain import perception, stack
    from robot_loop.domain.moves import CUP_OFF
    from robot_loop.ports import NoSheet

    out = Path("outputs/look-check")
    body = build(out / "shots", seed=seed)
    body.see()
    cal = calibration.load("calibration/robot.json")
    rng = random.Random(seed)
    run.check("the arm parks clear of the cameras", body.move(*cal.park, CUP_OFF, 0.0) == "arrived")

    sightings, extras, blind = [], [], 0
    for i in range(scenes):
        run.raise_if_cancelled()
        body.scatter(cal.targets, rng)
        bottom = SHEET_Z + 1.0
        for name in sorted(body.sim.blocks)[: rng.randint(0, len(stack.ORDER))]:
            body.place(name, cal.stack.x, cal.stack.y, bottom, cal.stack.angle)
            bottom += body.sim.kinds[name].height
        body.settle(240)
        body.vary(rng)
        truth = body.visible()
        if i == 0:
            body.snapshot()
            markers = {}
            for name, path in body.shots[-1].items():
                markers[name] = sorted(detect_markers(cv2.imread(str(path))))
                run.add_artifact(path, name=f"look-{name}.jpg", description=f"The first scene from {name}")
            run.add_results({"markers_in_first_scene": markers})
            print(f"markers in the first scene: {markers}", flush=True)
        try:
            seen = body.look()
        except NoSheet as e:
            print(f"scene {i}: {e}", flush=True)
            blind += 1
            continue
        s, e = perception.match(truth, seen, 40.0)
        sightings += s
        extras += e
        print(f"scene {i}: {sum(x.seen is not None for x in s)}/{len(truth)} found, {len(e)} extra", flush=True)

    errors = perception.summarise(sightings, extras)
    run.add_results({"scenes": scenes, "blind_looks": blind, "errors": [asdict(e) for e in errors]})
    noise = out / "vision_noise.json"
    noise.write_text(json.dumps(perception.to_dict({e.kind: perception.noise_of(e) for e in errors}), indent=2) + "\n")
    run.add_artifact(noise, name="vision_noise.json", description="Each kind's measured noise, for run_fake --vision-noise")
    run.check("both cameras see the sheet in every scene", blind == 0, detail=f"{blind} of {scenes} blind")
    run.check("vision finds every visible brick", bool(errors) and all(e.missed == 0 and e.extra == 0 for e in errors))
    run.check(
        "every brick is seen within 5 mm of where it is",
        bool(errors) and all(e.found and e.xy_max < 5.0 for e in errors),
        detail=", ".join(f"{e.kind} {e.xy_max:.1f} mm" for e in errors),
    )


@antioch.scenario(tags=["lrmate", "touch"], capture=False, config=CONFIG, kit_cache=KIT_CACHE)
def lrmate_touch_moves(run: antioch.ScenarioRun) -> None:
    import numpy as np

    from robot_loop.adapters.isaac.touch import lip_world

    body = build("outputs/touch-moves")
    start = (-240.0, 420.0, 100.0)
    corners = [
        start,
        (-140.0, 420.0, 100.0),
        (-140.0, 520.0, 100.0),
        (-240.0, 520.0, 100.0),
        start,
    ]
    answers = [body.move(*start, 0, 0)]
    before = body.cup_tip_mm()
    expected = np.array(lip_world(*start))
    square = [body.move(*c, 0, 0) for c in corners[1:]]
    after = body.cup_tip_mm()
    drift = float(np.linalg.norm(after - before))
    error = float(np.linalg.norm(after - expected))
    run.add_results(
        {
            "square_answers": answers + square,
            "return_drift_mm": drift,
            "start_error_mm": error,
        }
    )
    run.check(
        "square moves arrive",
        all(a == "arrived" for a in answers + square),
        detail=str(answers + square),
    )
    run.check(
        "square returns to its start within 1 mm",
        drift < 1 and error < 1,
        detail=f"{drift:.3f} mm drift, {error:.3f} mm from target",
    )

    outside = body.move(200.0, 420.0, 100.0, 0, 0)
    run.add_result("outside_box_answer", outside)
    run.check(
        "target outside the limit box answers rejected",
        outside == "rejected",
        detail=outside,
    )

    unreachable = body.move(-505.0, 695.0, 300.0, 0, 0)
    run.add_result("out_of_reach_answer", unreachable)
    run.check(
        "target inside the box but out of reach answers timeout",
        unreachable == "timeout",
        detail=unreachable,
    )


@antioch.scenario(tags=["lrmate", "pick"], capture=False, config=CONFIG)
def lrmate_pick_place(run: antioch.ScenarioRun) -> None:
    from dataclasses import replace

    from PIL import Image

    from robot_loop.application.attempt import attempt
    from robot_loop.domain.model import Target
    from robot_loop.domain.policy import Policy

    body = build("outputs/pick-place")
    policy = Policy(version=0)

    body.set_scene([("yellow_2x4_1", -200.0, 300.0, 10.0)])
    centred = attempt(body, policy, body.look()[0], Target(-200.0, 600.0), "sim", truth=body.truth())
    run.add_results({"centred": {"outcome": centred.outcome, "moves": centred.moves, "after": body.truth()}})
    run.check(
        "a brick under the cup is placed",
        centred.outcome == "placed",
        detail=centred.outcome,
    )
    shots = body.shots[-1]
    sizes = {name: Image.open(path).size for name, path in shots.items()}
    run.add_result("camera_sizes", {k: list(v) for k, v in sizes.items()})
    run.check(
        "both fixed cameras render at 1920 x 1080",
        sorted(sizes) == ["cam_a", "cam_b"]
        and all(s == (1920, 1080) for s in sizes.values()),
    )
    for name, path in shots.items():
        run.add_artifact(
            path, name=f"placed-{name}.jpg", description=f"The placed brick from {name}"
        )

    body.set_scene([("khaki_tall_2x4_1", -150.0, 350.0, 0.0)])
    truth = body.truth_of("khaki_tall_2x4_1")
    off = attempt(body, policy, replace(truth, x=truth.x + 12.0), Target(-200.0, 600.0), "sim", truth=body.truth())
    run.add_results({"off_centre": {"outcome": off.outcome, "cup_offset_mm": 12.0, "after": body.truth()}})
    run.check(
        "a cup landing outside the cup room gives not_lifted",
        off.outcome == "not_lifted",
        detail=off.outcome,
    )


@antioch.scenario(tags=["lrmate", "batch"], capture=False, config=CONFIG)
def lrmate_batch(
    run: antioch.ScenarioRun,
    task: str = "place",
    attempts: int = antioch.param(
        200, ge=1, le=2000, description="Attempts in a place batch, or stack runs in a stack batch"
    ),
    seed: int = 1,
    explore_mm: float = antioch.param(
        10.0, ge=0.0, description="Random correction added before each pick, in mm"
    ),
    speed: float = antioch.param(
        5.0, ge=0.5, le=10.0, description="Move speed as a multiple of 100 mm/s"
    ),
    policy: str = "",
    camera: str = "seeded",
    device: str = antioch.param("", description="Physics device, cpu or cuda; empty keeps Isaac's choice"),
    # A/B on PR #131 (16 v0 stack steps each): Fabric with 0 threads ran 0.95 s/step against 1.54 off, with identical outcomes
    fabric: bool = antioch.param(True, description="Physics writes poses to Fabric instead of USD"),
    threads: int = antioch.param(0, ge=-1, description="PhysX CPU threads; -1 keeps Isaac's choice"),
    see: bool = antioch.param(False, description="Find the bricks with the real vision in the rendered frames"),
) -> None:
    """A batch of single-brick attempts (task place), or of stack runs each followed by an unstack run (task stack).

    `camera` is `seeded`, a measured marker bias in a direction the seed draws, or `real`, the real arm's measured bias and look noise."""
    import random
    import tarfile
    import time
    from collections import Counter, defaultdict
    from pathlib import Path

    from robot_loop.adapters import block_file, local
    from robot_loop.adapters.isaac.body import camera_error, real_camera
    from robot_loop.adapters.isaac.cell import tune_physics
    from robot_loop.adapters.robot import calibration
    from robot_loop.application.batch import run_batch
    from robot_loop.application.publish import publish_telemetry
    from robot_loop.application.stack_run import run_cycles
    from robot_loop.domain import log, stack
    from robot_loop.domain.policy import Policy, from_json

    if task not in ("place", "stack"):
        raise ValueError(f"task must be place or stack, not {task!r}")
    if camera not in ("seeded", "real"):
        raise ValueError(f"camera must be seeded or real, not {camera!r}")
    out = Path("outputs/batch") / run.scenario_run_id
    physics = tune_physics(device, fabric, threads)
    print(f"physics: {physics}", flush=True)
    body = build(out / "shots", speed=speed, seed=seed + 1, full_size=False)
    rng = random.Random(seed)
    if policy.startswith("{"):
        policy = from_json(policy)
    elif policy:
        policy = local.load_policy(policy)
    else:
        try:
            policy = local.load_policy(local.latest_policy("policies"))
        except FileNotFoundError:
            policy = Policy(version=0)
    if camera == "real":
        body.camera_error, body.noise_mm = real_camera(rng)
    else:
        body.camera_error = camera_error(rng)
    if see:
        body.see()
    rows = out / "runs" / "sim" / f"{run.scenario_run_id}.jsonl"
    sink = local.Folder(out / "telemetry")
    batch_id = f"sim-real-{run.scenario_run_id}" if camera == "real" else f"sim-{run.scenario_run_id}"

    started = time.time()
    if task == "stack":
        cal = calibration.load("calibration/robot.json")
        tower = stack.Tower(stack.ORDER, cal.stack, cal.targets, block_file.load(), cal.park if see else None)

        def publish(t):
            publish_telemetry(sink, t)
            local.append_rows(rows, [t.episode])

        def reset(why: str) -> bool:
            print(f"  reset: {why}", flush=True)
            body.scatter(tower.free, rng)
            body.vary(rng)
            return True

        body.scatter(tower.free, rng)
        body.vary(rng)
        episodes = run_cycles(
            body, policy, tower, attempts, "sim", publish, rng, reset, explore_mm, batch_id,
            say=lambda line: print(line, flush=True), cancelled=run.raise_if_cancelled, truth=body.truth,
        )
    else:
        episodes = run_batch(
            body, policy, attempts, rng, explore_mm, sink, "sim",
            keep=lambda ep: local.append_rows(rows, [ep]), cancelled=run.raise_if_cancelled, batch_id=batch_id,
        )
    wall = time.time() - started

    read_back = local.read_rows(rows.parent)
    round_trips = all(log.from_line(log.to_line(ep)) == ep for ep in read_back)
    outcomes = Counter(ep.outcome for ep in episodes)
    results = {
        "task": task,
        "steps": len(episodes),
        "policy_version": policy.version,
        "camera": camera,
        "camera_error_mm": list(body.camera_error),
        "see": see,
        "outcomes": dict(outcomes),
        "success_rate": outcomes["placed"] / max(1, len(episodes)),
        "seconds_per_step": wall / max(1, len(episodes)),
        "physics": physics,
    }
    if task == "stack":
        by_level = defaultdict(list)
        for ep in episodes:
            by_level[f"{ep.task}@{ep.level}"].append(ep.reward)
        results["stack_rate"] = stack.stack_rate(episodes, len(stack.ORDER))
        results["stack_runs"] = len({ep.stack_id for ep in episodes if ep.task == "stack"})
        results["placed_by_level"] = {k: f"{sum(v)}/{len(v)}" for k, v in sorted(by_level.items())}
        run.check(f"{attempts} stack runs start", results["stack_runs"] == attempts)
    else:
        run.check(f"{attempts} attempts complete in one run", len(episodes) == attempts)
    run.add_results(results)
    run.check("every step is published as a row", len(read_back) == len(episodes))
    run.check("every row passes the episode-log checks", round_trips)

    archive = out / "bundles.tar.gz"
    with tarfile.open(archive, "w:gz") as tar:
        tar.add(out / "telemetry", arcname="telemetry")
        tar.add(out / "runs", arcname="runs")
    run.add_artifact(
        archive,
        name="bundles.tar.gz",
        description="Every step's telemetry bundle and the episode rows",
    )


def configure_sorting_camera(body, seed):
    import random

    body.rng = random.Random(seed + 10000)
    body.camera_error = (8, 6)
    body.noise_mm = (2.0, 2.0)


@antioch.scenario(tags=["lrmate", "sorting", "rgb"], capture=False, config=CONFIG, kit_cache=KIT_CACHE)
def lrmate_sorting_rgb(run: antioch.ScenarioRun) -> None:
    """Capture both cell cameras on held-out layout 1000, in replay and fresh Isaac trials."""
    import json
    from pathlib import Path

    from PIL import Image

    case = json.loads(Path("sim/sorting_rgb_case.json").read_text())
    out = Path("outputs/sorting-rgb")
    body = build(out, speed=8.0)
    names = sorted(body.sim.kinds)

    def setup(positions):
        body.set_scene(
            [
                (name, b["x"], b["y"], b["angle"])
                for name, b in zip(names, positions, strict=True)
            ]
        )

    def capture(label):
        for _ in range(32):
            body.sim.world.step(render=True)
        for camera, pixels in body.sim.render().items():
            path = out / f"{label}-{camera}.jpg"
            Image.fromarray(pixels).save(path, quality=94)
            run.add_artifact(
                path, description=f"Held-out layout 1000, {label}, Isaac RGB {camera}"
            )
            run.check(
                f"{label} {camera} RGB",
                pixels.shape == (1080, 1920, 3) and float(pixels.std()) > 5,
            )

    run.add_result("fixture_revision", case["source"])
    run.add_result("layout_seed", case["seed"])
    park = json.loads(Path("calibration/robot.json").read_text())["park"]
    park_move = (park["x"], park["y"], park["height"], 0, 0)
    run.add_result("replay-park", body.move(*park_move))
    for label, key in (("replay-before", "scatter"), ("replay-final", "fake_final")):
        setup(case[key])
        capture(label)
        run.add_result(label + "-poses", body.truth())

    capture_fresh_sort(run, body, case, setup, capture, park_move)


def capture_fresh_sort(run, body, case, setup, capture, park_move):
    import json

    from robot_loop.adapters.fake.world import by_kind
    from robot_loop.application.attempt import attempt
    from robot_loop.domain.model import Block
    from robot_loop.domain.policy import Policy, from_json
    from robot_loop.domain.sorting import sort_targets, sort_verdict

    kinds = by_kind(body.sim.kinds)
    for label, policy in (
        ("fresh-v0", Policy(0)),
        ("fresh-experimental", from_json(json.dumps(case["fake_policy"]))),
    ):
        run.raise_if_cancelled()
        setup(case["scatter"])
        run.add_result(label + "-initial-park", body.move(*park_move))
        configure_sorting_camera(body, case["seed"])
        capture(label + "-before")
        initial = body.look()
        steps = []
        for block, target in sort_targets(initial):
            ep = attempt(
                body,
                policy,
                block,
                target,
                "sim",
                task="sort",
                others=tuple(b for b in initial if b != block),
            )
            steps.append(
                {
                    "kind": block.kind,
                    "target": [target.x, target.y],
                    "outcome": ep.outcome,
                    "moves": ep.moves,
                }
            )
        run.add_result(label + "-final-park", body.move(*park_move))
        capture(label + "-final")
        truth = body.truth()
        run.add_result(
            label,
            {
                "steps": steps,
                "final": truth,
                "released": body.held is None,
                "truth_verdict": sort_verdict(
                    [Block(**b) for b in truth.values()], kinds
                ),
                "observed_verdict": sort_verdict(body.look(), kinds),
            },
        )


@antioch.scenario(
    tags=["lrmate", "appearance"], capture=False, config=CONFIG, kit_cache=KIT_CACHE
)
def lrmate_alloy_reference(run: antioch.ScenarioRun, sorting: bool = False) -> None:
    """Render the recorded arrangement with the measured camera pair, before and after the visual edits."""
    import json
    from collections import Counter
    from pathlib import Path

    from PIL import Image

    from sim.appearance.render import appearance

    out = Path("outputs/camera-match")
    body = build(out, speed=8)
    poses = json.loads(
        Path("sim/appearance/c85967afa80a4a0aa416d3cc5adf0d8e.json").read_text()
    )
    counts = Counter()
    bricks = []
    for p in poses:
        counts[p["kind"]] += 1
        bricks.append(
            (p["kind"] + "_" + str(counts[p["kind"]]), p["x"], p["y"], p["angle"])
        )
    body.set_scene(bricks)
    park = json.loads(Path("calibration/robot.json").read_text())["park"]
    run.add_result("park", body.move(park["x"], park["y"], park["height"], 0, 0))
    palette = json.loads(Path("sim/appearance/palette.json").read_text())

    def capture(stage):
        for _ in range(32):
            body.sim.world.step(render=True)
        for cam, rgb in body.sim.render().items():
            path = out / f"{stage}-{cam}.jpg"
            Image.fromarray(rgb).save(path, quality=96)
            run.add_artifact(
                path, description=f"{stage}, {cam}, Alloy-matched visual study"
            )
            run.check(
                f"{stage} {cam} RGB",
                rgb.shape == (1080, 1920, 3) and float(rgb.std()) > 5,
            )

    for stage in ("baseline", "matched"):
        if stage == "matched":
            appearance(body, palette)
        capture(stage)
    run.add_result("palette", palette)
    run.add_result("poses", body.truth())

    if sorting:
        case = json.loads(Path("sim/sorting_rgb_case.json").read_text())

        def setup(positions):
            body.set_scene(
                [
                    (name, b["x"], b["y"], b["angle"])
                    for name, b in zip(sorted(body.sim.kinds), positions, strict=True)
                ]
            )

        park_move = (park["x"], park["y"], park["height"], 0, 0)
        capture_fresh_sort(run, body, case, setup, capture, park_move)
