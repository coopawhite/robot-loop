# The LR Mate on Antioch: model check and cube challenge

**UNTESTED AGAINST ANTIOCH AND ISAAC.** Built on 4 December 2026 from the scraped Antioch docs
(`docs/antioch_docs/`) and tested on this laptop against a MuJoCo stand-in and a stand-in SDK. The Isaac code
(`cloud/backends/antioch_lrmate.py`) has only been run against stubbed Isaac modules. Expect small fixes on the day.
Simulation only: nothing here talks to the real robot.

## 1. Read this first: every run is public to the whole org

The "Alloy Robotics Hackathon" org has 57 members from every team. **Every scenario run is visible to and
downloadable by all of them**: the scenario name, project, tags, parameters, results, checks, logs and artifacts.
The settings have no private option. Org Secrets are environment variables that any org session can read. So:

* **Develop on the laptop** with the MuJoCo stand-in (section 4). Use Antioch only for the final confirmation run
  and the submission.
* **Stealth mode is the default.** The scenarios are called `arm_check_a` (model check) and `arm_check_b`
  (cube challenge), with tag `check`. Their only parameters are `seed` and `cfg`, an 8-character hash that names a
  preset in `cloud/lrmate/presets.py`. The plan and the geometry are inside the uploaded code, not in the
  parameters. Results are only `passed`/`of` (model check) and `n`/`ok`/`placed` (challenge). Check names are
  neutral (`a1 joints` ... `a7 camera`, `b1 setup`, `b3 rate`). Nothing about plans or coordinates is printed.
  Prim names are neutral (`arm`, `item_1`). No telemetry images and no artifacts are uploaded unless you add
  `+a` to cfg, and then only frames at 320 px or less.
* **Final mode** (`prep --final`) is only for the submission run. It uses the team's names, which match Cooper's
  run: `lrmate_model_check` and `lrmate_cube_challenge`, tags `lrmate`, `validation`, full parameters, results
  and frames.
* **Nothing here reads, asks for or stores a key or an org Secret.** You sign in yourself (`uv run antioch auth login`).
* **The source code is probably visible too.** Antioch keeps each run's saved source so that `scenario rerun`
  works. We have not checked whether other members can download it, so assume they can. That source includes
  `vendor/robot_lab/cloud/lrmate` (presets, plans, suction model). Stealth mode hides the run page, not the code.
* **Cooper's four existing `lrmate_model_check` runs** (project `robot-loop`) are visible to everyone already.
  Deleting them is Cooper's decision: each run page has a **Delete scenario run** button.

All the names are set in one place: `cloud/lrmate/exposure.py` (`STEALTH` and `FINAL`).

## 2. What is in the package

| File | What it does |
|---|---|
| `cloud/lrmate/robot.py` | Robot table (from `lab/export_urdf.py`), scene config (`config/cell.json` plus `config/hackathon_cell.json`, read only), nominal layout, FK frames |
| `cloud/lrmate/usd_robot.py` | Pure usd-core robot builder (flat links, `PhysicsArticulationRootAPI`, fixed root joint, revolute joints with limits in degrees, angular position drives, masses, convex-hull collision meshes, `flange`/`tool0`/`suction_tool`/`cup_tip` frames) and a USD FK checker that reads any UsdPhysics articulation, including Isaac's URDF importer output |
| `cloud/lrmate/suction.py` | The seal test and hold force from `lab/sim.py` and `lab/hackathon.py`, written analytically: ring on the face, gap at most +1 mm, plunger 35 mm, tilt up to 20 deg, F = vacuum x area, peel |
| `cloud/lrmate/plan.py` | Plan JSON, default plans (pad, sort, stack) and a compiler to a 60 Hz joint path (IK from `lab/kinematics.py`, trapezoid moves, wrist-flip guard) |
| `cloud/lrmate/challenge.py` | Engine-neutral scenario logic: model check (Cooper's 7 checks) and cube challenge (N jittered envs, suction attach and release, hold check, scoring) |
| `cloud/lrmate/engine_mujoco.py` | The local stand-in engine |
| `cloud/backends/antioch_lrmate.py` | The Isaac Sim 6.0.1 engine (same interface) |
| `cloud/lrmate/scenario_impl.py`, `exposure.py`, `presets.py` | Scenario bodies, the exposure modes, the presets |
| `cloud/lrmate/antioch_project/` | `antioch.yaml` (schema 6), `Dockerfile` (`FROM antioch-engine/isaac-sim-6.0.1:0.5.748`, no pip), `pyproject.toml` (Python 3.12, `antioch-sim[isaac-sim]==0.5.748`), `src/scenarios.py`, `src/main.py` |
| `cloud/lrmate/prep.py` | `python -m cloud.lrmate prep` makes `build/antioch_lrmate` with only the files the scenarios import (1.4 MiB) |
| `scripts/antioch_lrmate_prep.bat`, `_local.bat`, `_run.bat` | Windows entry points |
| `tests/test_lrmate_antioch.py` | 11 tests, about 40 s (3 skip without usd-core) |

### How the Isaac scenario works
* **Robot.** Built at run time by the usd-core builder. Final mode also tries Isaac's URDF importer first
  (`robot_source=auto`), checks its output against the FK (must be within 1 mm), and falls back if not. Stealth
  mode never runs the importer, because its log names the robot. The robot is referenced into each env at
  `/World/envs/env_N/Mount/<arm>`, so the base sits at WORLD Z -330 mm on the plate. Our drive gains
  (1e4 N.m/deg, 50 N.m.s/deg) are written onto every revolute joint.
* **Envs.** Each env has its own origin and is lifted 330 mm so the plate top sits at Isaac Z = 0. Inside an env,
  coordinates are FANUC WORLD. All prims are created before `world.reset()`, as the docs require.
* **Suction.** Before reset, each env gets one disabled `PhysicsFixedJoint` per cube (link_6 to cube). When the
  seal criterion is met with the vacuum on, the joint's frame is set and the joint is enabled. Vacuum off
  disables it. From 0.2 s after the seal, if the cube is more than 8 mm from where the joint should hold it, that
  env switches to teleporting the cube with the cup (counted in `attach_fallbacks`).
* **Cameras.** A DomeLight (300) and a DistantLight (600) are added. Three capture methods are tried in order:
  1. The viewport (`set_camera_view` on `/OmniverseKit_Persp`, then `antioch.capture_viewport()`, with the first
     frame thrown away). This is the method the organisers' starter and `reel_so101` use.
  2. A replicator render product with the `rgb` annotator.
  3. `isaacsim.sensors.camera.Camera`.

  Each method is rendered for 3 to 10 warm-up frames, then given up to 30 frames to pass an exposure gate
  (mean 10 to 235, std at least 4). A blank or black frame fails the gate. The method that works is reused.

### The plan JSON
`challenge/plan_schema.json` did not exist when this was written. Our minimal compatible format is documented
at the top of `cloud/lrmate/plan.py`. In short, it has `units: mm`, `frame: world`, and `steps` of
`{op: move|pick|place|wait|check, xyz_mm, yaw_deg, speed_pct, note}`:
* `xyz_mm` is the cup tip position.
* For `pick` it is the cube's top face. For `place` it is where the held cube's top face should end up.
* Optional fields: `pick.cube`, `place.on` (`pad`, `zone:NAME`, `cube:COLOUR`), `approach_mm`, `press_mm`
  and `dwell_s`.

Useful commands:
* Print a default plan: `python -m cloud.lrmate plan --task sort --cube-set large`.
* Check a plan's reach: `python -m cloud.lrmate check-plan my_plan.json`.
* Run a plan locally: `python -m cloud.lrmate local challenge --cfg pad_orig_42 --plan my_plan.json`.
* Use a plan on Antioch:
  * Final mode: `--set plan_file=plans/my_plan.json`, with the file in `build\antioch_lrmate\plans\`.
  * Stealth: add a preset with a `"plan": {...}` field to `cloud/lrmate/presets.py`, then prep again and use its
    new hash.

## 3. Local verification (4 Dec, this laptop)
* **usd-core robot against `lab/kinematics.py` FK.** 25 random poses across the full joint limits plus 6 fixed
  poses: largest error 0.00003 mm on link_6, tool0 and cup_tip, at both 140 and 245 mm cup offsets.
* **MuJoCo stand-in model check.** All 7 checks pass: flange and cup tip within 1e-13 mm, plate -330.00 mm,
  cameras exposed (mean 34 to 149).
* **Stand-in cube challenge, 16 envs, seed 0, 12 mm jitter, 60 % speed, 42 mm cup on the organisers' cubes.**
  The 42 mm cup can only seal on blue.

  | Preset | Success | Wilson 95 % | Max seated gap | Max xy error | Cycle time |
  |---|---|---|---|---|---|
  | `pad_orig_42` (blind) | 4/16 | 10 to 49 % | 0.12 mm | 6.0 mm | 8.6 s |
  | `pad_orig_42_cam` (re-aimed at each cube, 1.5 mm noise) | 16/16 | 81 to 100 % | 0.11 mm | 3.4 mm | 8.6 s |
  | `pad_orig_20_cam` (20 mm cup, red 25 mm cube) | 14/16 | | | | 10.2 s |

  Large-cube sort with the camera: 2/2, all 6 cubes placed, 38.9 s.
* **Stand-in SDK runs of both scenarios, through the prepared folder's vendored code.** Stealth reports only
  `{passed: 7, of: 7}` and `{n, ok, placed}`, with no artifacts. Final reports Cooper's 7 check names.
* **Isaac engine against stubbed Isaac modules.** 3 envs are built. Articulation and link expressions match all
  3. Cup tip and flange are within 0.001 mm of FK at the authored pose. Plate top is -330 mm. The suction joints
  are created disabled and enable and disable correctly. The viewport capture passes the gate, and a blank
  viewport falls through every method and reports why. In stealth, no prim name contains "lrmate" or "cube".
* `MUJOCO_GL=egl python3 tests/run_everything.py`: 22/22 test files clean (4 Dec, 18:17).

## 4. Develop on the laptop (no Antioch)
```
scripts\antioch_lrmate_local.bat                       model check + pad_orig_42 on the stand-in (16 envs)
scripts\antioch_lrmate_local.bat pad_orig_20_cam       any preset (python -m cloud.lrmate presets)
python -m cloud.lrmate local scenarios                 both Antioch scenarios through the stand-in SDK (stealth)
python -m cloud.lrmate local scenarios --final         ... with the final names
```
Frames and `challenge_results.json` go to `outputs\lrmate_local\`.

## 5. On Antioch (Windows PowerShell, from the repo folder)

The project is Cooper's **robot-loop**. Get its `antioch.yaml` from Cooper (only the `id:` line matters) and save
it, for example as `C:\temp\robot-loop.yaml`.

| # | Type | You should see | If not |
|---|---|---|---|
| 1 | `scripts\antioch_lrmate_prep.bat --id-from C:\temp\robot-loop.yaml` | `11/11 passed` (with `, 3 skipped` if usd-core is not installed: `.venv\Scripts\python -m pip install usd-core` runs those too), then JSON with `"mode": "stealth"`, `"id_set": true`, `"fits": true` and the preset hashes | Without Cooper's file, make a new project: in an empty folder `uv init --bare --python ">=3.12,<3.13"`, `uv add "antioch-sim[isaac-sim]==0.5.748"`, `uv run antioch init`, then use that `antioch.yaml` |
| 2 | `cd build\antioch_lrmate`, `uv sync`, `uv run antioch auth whoami` | the hackathon org | `uv run antioch auth login` (you confirm in the browser), `uv run antioch auth switch` |
| 3 | `uv run antioch scenario collect --all-cases` | `arm_check_a` (case c0), `arm_check_b` (cases c0 to c9). No compute is used | "unknown key": compare `antioch.yaml` with the one `antioch init` wrote |
| 4 | `uv run antioch scenario run arm_check_a --no-stream` | **Passed**; checks a1 to a7 pass; results `passed 7, of 7`. The first build takes several minutes | see section 6 |
| 5 | `uv run antioch scenario run arm_check_b --set cfg=smoke --no-stream` | **Passed**, `n 1, ok 1, placed 1` | `--set cfg=b85c086b` (smoke_teleport: teleported joints, cube follows the cup) |
| 6 | Confirmation: `uv run antioch scenario run arm_check_b --set cfg=0a04cf2b --set seed=1 --no-stream` | `n 16`, `ok` about 16 (stand-in: 16/16) | `cfg=53d0494e` (teleport fallback) |
| 7 | Frames for yourself (public, low-res): add `+a`, e.g. `--set cfg=0a04cf2b+a`, then `uv run antioch scenario download RUN_ID` | PNGs of 320 px or less in `outputs\RUN_ID\` | |
| 8 | **Submission only:** from the repo folder `python -m cloud.lrmate prep --final`, then in `build\antioch_lrmate` `uv run antioch scenario run lrmate_model_check --no-stream` and `uv run antioch scenario run lrmate_cube_challenge --set preset=pad_orig_42_cam --no-stream` | Cooper's 7 checks pass. Results include `success_rate`, `seated_gap_mm_max`, `cycle_time_s`, `per_env`. Artifacts: `cam_a.png`, `top.png`, `third_person.png`, frames, `challenge_results.json` | Then run `prep` again (without `--final`) to go back to stealth |

`scripts\antioch_lrmate_run.bat check | smoke | HASH [SEED] | final` types steps 4, 5, 6 and 8 for you.
Preset hashes: `python -m cloud.lrmate presets`. The current ones are:

| Hash | Preset |
|---|---|
| `1dc8d43d` | smoke |
| `ebc3cbe2` | pad_orig_42 |
| `0a04cf2b` | pad_orig_42_cam |
| `e85ceb51` | pad_orig_20_cam |
| `7f37fca1` | sort_orig_20_cam |
| `3b401a71` | sort_large_42 |
| `23ccc17e` | sort_large_42_cam |
| `e5fed970` | stack_large_42_cam |
| `b85c086b` | smoke_teleport |
| `53d0494e` | pad_orig_42_teleport |

Hashes change if a preset changes.

When finished, run `uv run antioch session list`, then `uv run antioch session release ID` for any leftover
session. Ctrl-C only detaches. To stop a run: `uv run antioch scenario cancel RUN_ID`.

## 6. Likely failures and fixes
| Symptom | Fix |
|---|---|
| Build error on the `FROM` line | Copy the `FROM` line that `antioch init` wrote in your scratch folder into `build\antioch_lrmate\Dockerfile` (and into `cloud/lrmate/antioch_project/Dockerfile`) |
| Errored, `isaacsim.core.prims` / `Articulation` / `RigidPrim` / `FixedCuboid` in the log | Isaac 6.0.1 renamed something. In stealth mode the error text is cut to its type: run locally in final mode, or send `uv run antioch scenario logs RUN_ID` (last 30 lines) to Claude. Every Isaac call is in `cloud/backends/antioch_lrmate.py` |
| a3 tracking fails (more than 0.01 rad) | The drives are too soft or too stiff. Try `cfg=b85c086b` (teleport). Final mode: `--set drive=teleport` or `--set stiffness=1e5` |
| a4 / a5 (flange / tool point) fails | Read the number in the check detail (mm). Around 330 mm means the robot is not on the mount offset. Around 245 mm means the cup offset differs (`config/hackathon_cell.json` tool) |
| a7 camera fails | All three capture methods failed the exposure gate. Final mode shows each method's reason in the check detail. Likely cause: no renderer in headless mode. Try `--stream` once (the viewport then renders), or raise the light intensities in `IsaacLrmateEngine.build` |
| b3 rate low, results show `ok` much less than `n` | Compare with the same cfg locally (`scripts\antioch_lrmate_local.bat NAME`). If local is fine, the suction joint may not hold in Isaac: run `cfg=53d0494e` (attach by teleport) |
| Run killed near 14 to 15 minutes | 16 envs plus start-up is too slow. Use 8-env presets, or try `--timeout 20m` if the org allows more than the 15 min default (the run timeout includes start-up; ours asks for 840 s). Managed run sessions release after 5 idle minutes; that does not affect a running scenario |
| Queued for a long time | Fewer parallel runs; `--queue-timeout` defaults to 1 h |
| Asset version errors | We load NO Antioch assets (the robot is built at run time; plate, pad and cubes are generated), so there is nothing to pin. If you push our USD yourself (`src/main.py` writes `outputs/asset/arm.usd`), always pass `--version` and load it with `version=` |
| `python` not found in the .bat | Use the repo's `.venv` (the .bat files pick it up) or install Python 3.12 |

## 7. For Cooper
Your `lrmate_model_check` run fdb96a (4 Dec, 5:00 pm, project robot-loop) passed six checks and failed
"camera view captured". It did write `cam_a.png`, so the camera existed. The picture was almost certainly blank or
dark: the scene had no lights, or it was captured before the renderer had warmed up.

**What changed compared with your run:**
* Same scenario name in final mode (`lrmate_model_check`), same project, same tags (`lrmate`, `validation`),
  same joint names (`joint_1` to `joint_6`).
* The same 7 check names, word for word.
* The same plate height (top at WORLD Z -330 mm).
* The camera fix:
  * a DomeLight and a DistantLight are added;
  * warm-up renders before reading;
  * an exposure gate (mean and std, so a blank frame cannot pass) with up to 30 retries;
  * fallbacks from viewport to replicator to camera sensor;
  * the method that worked is recorded in the results (`camera_methods`).
* Flange and cup tip are compared with lab/kinematics (the URDF's FK) at the joint angles the physics actually
  reached, at 5 poses. The cup tip offset is 245 mm (`config/hackathon_cell.json`).
* The cube challenge runs alongside it (`lrmate_cube_challenge`).
* Stealth names are now the default (section 1), because every run is public to the org. Please consider deleting
  your four earlier runs. That is your call: use the **Delete scenario run** button on each run page.

**How to run it.** Use section 5 with your own `antioch.yaml`:
`python -m cloud.lrmate prep --id-from PATH\antioch.yaml`.
* Day to day: `uv run antioch scenario run arm_check_a`.
* With your names: `prep --final`, then `uv run antioch scenario run lrmate_model_check --no-stream`.

**How to compare with your run.**
* In the console, open **Scenarios**, tick your run fdb96a and the new `lrmate_model_check` run, then
  **Compare**. The check names line up one to one.
* A stealth run lines up by order: `a1` = six named arm joints, ..., `a7` = camera view captured.
* Numbers to compare:
  * `flange_err_max_mm` and `cup_tip_err_max_mm`: both should stay under 1 mm.
  * `track_err_max_rad`: under 0.01.
  * `plate_top_mm`: -330.
  * `camera_methods`.
* If your run used a different robot USD (for example one pushed as an asset), compare `robot_source` and
  `engine_notes` in the results.

## 8. Open risks
* **Untested in Isaac.** The most likely breaks are:
  * `isaacsim.core.prims` view signatures;
  * `World.render()`;
  * toggling `physics:jointEnabled` while playing (the teleport fallback covers this);
  * the URDF importer command names in 6.0.1 (final mode only; falls back to usd-core).
* **Drive units.** UsdPhysics angular drives are per degree; PhysX reads them that way. If the arm is floppy or
  jittery, use the teleport presets.
* **The suction model is an estimate** (50 kPa, 0.8 effective diameter: `config/hackathon_cell.json`). There is no
  random leak in these runs, so they are deterministic.
* **Arm-to-cube collisions.** None in the MuJoCo stand-in. In Isaac the links collide, the cup does not.
* **Nominal layout is our own choice.** Cubes are in a row at Y 330, the pad at (-200, 500) and the zones from
  the config. The organisers' scoring threshold for "placed" is our guess: pad 35 mm, seated gap 5 mm.
* **Exposure.** Saved source may be visible to all org members. Stealth hides names and results, not code.
  Antioch's automatic `telemetry.rrd` may record more than we log; we log nothing in stealth.
