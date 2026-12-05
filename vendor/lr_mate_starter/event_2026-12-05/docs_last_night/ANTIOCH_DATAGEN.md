# VLA training data on Antioch: randomised camera images from Isaac Sim

**UNTESTED AGAINST ANTIOCH AND ISAAC.** Built on the evening of 4 December 2026 from the scraped Antioch docs
(`docs/antioch_docs/`). Everything except the Isaac calls was tested on this laptop with the MuJoCo stand-in and
the stand-in SDK (`tests/test_datagen.py`, 17 tests). The Isaac engine (`cloud/datagen/engine_isaac.py`) has only
been run against stub Isaac modules on a real usd-core stage. Expect small fixes on the day. Simulator only: nothing here talks to a real robot.

**Why.** The real webcams' poles come off for transport and are re-mounted, so their angles are never exactly
the same twice. A vision-language-action (VLA) policy should therefore be trained on images taken from randomised
camera poses. Isaac renders more realistic images than MuJoCo, and Antioch runs many sessions in parallel on GPUs.

**Decision for tonight (4 Dec): no bulk Antioch generation.** Runs are visible to every team and use account
hours, and the real task is only announced at 10 am Saturday. The package is ready so that, about 10 minutes
after the brief, the team can do the four steps in section 1.

## 1. Saturday: from the brief to a dataset (Windows PowerShell, from the repo folder)

| # | Do this | You should see | If not |
|---|---|---|---|
| 1 | **Edit the task.** Open `cloud\datagen\task.json` and set `"robot"` (`so101` or `lrmate`) and `"challenge"`. The challenge is an id from `config\challenges\` (for example `pad_place`, `stack_two`, `sort_colours`, `tower_three`) or a spec file. To make a spec from the brief: `python -m challenge new "stack the red cube on the green cube" --spec-out C:\temp\brief.json`, then set `"challenge": "C:\\temp\\brief.json"`. You can skip the edit and pass `--robot` and `--challenge` in step 2 instead. Check it with `python -m cloud.datagen task` | JSON listing the moves (for example `red_cube -> pad`), the `main` and `smoke` hashes, and `episodes_per_run` | `SpecError`: the spec's goal type is not one of `place_on_target`, `sort_into_zones`, `stack`, `sequence` or `instruction` |
| 2 | **Prep.** `scripts\antioch_datagen_prep.bat --id-from C:\temp\robot-loop.yaml` (Cooper's project file; only its `id:` and `name:` lines are read). This makes `build\antioch_datagen`. For the SO-101 it also records 48 expert episodes with our MuJoCo skills (about 40 s). | JSON with `"id_set": true`, `"fits": true`, `"main"` and `"smoke"` hashes, then the exact run commands | `no expert episode succeeded`: the skills cannot do that spec. Try `--robot lrmate` or a simpler spec. No project file: see section 6 |
| 3 | **Launch N parallel quiet runs.** `cd build\antioch_datagen`, `uv sync`, `uv run antioch auth whoami` (the hackathon org; `uv run antioch auth login` if not), then `cd ..\..` and `scripts\antioch_datagen_run.bat 4` | `uv run antioch scenario run data_a --set cfg=HASH --set seed=1,2,3,4 --parallel 4 --no-stream --detach`, then an **invocation id**. Watch the runs in the console (Scenarios, `data_a`) | Queued for a long time: the session limit (`auth whoami`) queues extra runs. Use fewer runs, and release idle sessions (section 4) |
| 4 | **Download and merge** when the runs have finished (about 10 to 15 min): `scripts\antioch_datagen_merge.bat INVOCATION_ID` | `N/N runs downloaded`, then JSON with `episodes`, `frames`, `duplicates_dropped`, `writer` and `out`: `datasets\vla_sim` | `download` failed: see section 4 (console download) |

More data: `scripts\antioch_datagen_run.bat 8 5` runs 8 more, with seeds 5 to 12. New seeds give new data, and
the same seed gives the same episodes again (merge drops the duplicates).

Train on `datasets\vla_sim`: see **docs/VLA.md** (written by the other agent). The dataset is in LeRobot format,
so `lerobot-train --dataset.repo_id=local/vla_sim --dataset.root=datasets/vla_sim ...` reads it (section 5).

### Optional, tonight or Saturday: prove the pipeline with one tiny run
**No one has to run this.** If Alastair chooses to, it is one low-res episode (96 px) in about 5 minutes,
including Isaac start-up. It uses about 0.1 session-hours and is visible to the org like any other run:

```
scripts\antioch_datagen_prep.bat --id-from C:\temp\robot-loop.yaml
cd build\antioch_datagen ; uv sync ; cd ..\..
scripts\antioch_datagen_run.bat smoke
```

You should see **Passed**, results `n 1, ok 0 or 1`, check `d1` passing, and one artifact `part_1.zip`. Then
download it with `scripts\antioch_datagen_merge.bat` (no id: every passed `data_a` run of yours from the last
day). Look at a picture in `outputs\datagen\RUN_ID\part_1.zip` (`ep_0000\top\000000.jpg`). If it fails, run
it again with `python -m cloud.datagen run --smoke --wait --verbose-errors` (cfg `HASH+v`). The failure reason
then includes the error message as well as the error type and our file:line. Send it, with
`uv run antioch scenario logs RUN_ID`, to Claude.

## 2. What every run does

The scenario is `data_a(seed, cfg)`. `cfg` is a preset hash; the presets are in `build\antioch_datagen\src\datagen.json`.

* **Episodes.** It generates K episodes (`episodes_per_run`, 40 by default). It stops starting new episodes when
  `budget_s` (540 s, measured from scenario entry) would be passed: the run limit is 15 min including Isaac
  start-up, and the scenario asks for 840 s. The zip of the episodes done so far is uploaded either way.
* **Expert motions.**
  * **SO-101** (the organisers' robot, `robots/so101-follower` v2, on `hackathon/so101-workcell` 1.0.0 with the
    xformOpOrder repair and the RobotMount pose, as in `cloud/backends/antioch_so101.py`). The expert is a bank of
    keyframe recordings of our skills (so101 + `challenge/runners.run_so101`), made at prep. Each bank entry is a
    layout from the challenge, with its cubes jittered by 12 mm, planned with the TRUE positions (so the expert
    "sees" the jitter). Each recording holds the commanded joint angles at 10 Hz. Episode `ep` of a run draws
    one entry (from `seed` and `ep`) and replays it linearly at physics rate with the organisers' gains (30/2,
    gripper 15/1). Cubes use the spec's sizes and masses. The pad is a light rigid box.
  * **LR Mate** (`cloud/backends/antioch_lrmate.py`, 1 env, stealth prim names). The expert is
    `cloud/lrmate/plan.py`'s default plan for the task (`pad`, `sort` or `stack`, from the spec's goal type). It is
    re-aimed at each episode's cubes (jitter 12 mm, 1.5 mm "camera" noise) and run by
    `cloud/lrmate/challenge.run_cube_challenge` with suction as a fixed joint.
* **Per-episode randomisation** (`cloud/datagen/randomise.py`; ranges in `task.json` `randomise`):

  | What | Range |
  |---|---|
  | top and front cameras | position ±40 mm per axis, rotation ±6° about each camera axis, vertical field of view ±5 % |
  | wrist camera | ±10 mm, ±4° in the wrist frame |
  | lights | dome intensity x 0.5 to 1.6, distant light x 0.6 to 1.5, its elevation 25 to 80°, any azimuth |
  | cubes | each RGB channel x (1 ± 0.15) |
  | table | any hue, saturation 0 to 0.35, value 0.35 to 0.85 |
  | distractors | 0 to 3 visual-only boxes or discs (no collision), kept away from the cubes, the pad and the robot base |
  | cube start positions | 12 mm (the expert sees it; `blind_jitter_mm` adds unseen open-loop noise, default 0) |
  | instruction | templated variants, e.g. "put the red cube on the pad", "place the red block onto the pad", "Red cube to the pad, please" |
* **Recording** at 10 Hz:
  * images from `top`, `front` and `wrist`, 224 px square (`image_size`; 224 to 256 recommended);
  * the measured state;
  * the action = the command the expert sends next (1/fps s ahead);
  * the instruction text and success. Success is the cube centre inside the target with its bottom seated within
    6 mm, checked after a 0.6 s settle. For the LR Mate it is the challenge's own scoring.
* **Output.** One zip per run, `part_<seed>.zip`, uploaded as the run's only artifact.

**Cameras in Isaac.**
* `top` and `front` are `UsdGeom.Camera` prims at the cell's camera poses:
  * SO-101: `config/so101_cell.json` top and front;
  * LR Mate: `top` and `cam_a` (the mast webcam guess).
* `wrist` is parented to the gripper link (SO-101: Menagerie's wrist_cam pose, computed at prep) or to `link_6`
  (LR Mate: beside the cup, looking past its tip).
* They are read through replicator render products and the `rgb` annotator. If that gives no picture, through
  the viewport, switching its active camera. A changed scene is re-rendered until the picture is lit.

### State and action (the same as `il/vla_dataset.py` `schema()`)
| Robot | observation.state | action |
|---|---|---|
| so101 | 6 joints, rad (measured): shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper | the 6 joint targets at the next frame, rad |
| lrmate | cup_x, cup_y, cup_z (mm, FK of the measured joints, FANUC WORLD), vacuum (0/1: cube attached), j1..j6 (pendant degrees) | cup_x, cup_y, cup_z of the commanded joints at the next frame, vacuum |

### The zip (`datagen-raw/1`, `cloud/datagen/raw.py`)
```
manifest.json                 robot, cfg, seed, fps, cameras, image_size, episodes, frames, engine, state/action names
ep_0000/meta.json             task, task_canonical, success, seed, episode, randomisation (the full draw), expert, goal_rows
ep_0000/data.npz              state (T, S), action (T, A), timestamp (T,)  float32
ep_0000/<camera>/000000.jpg   T frames per camera (JPEG q90 with Pillow, else PNG)
```

### The merged dataset (`python -m cloud.datagen merge ...`)
* **De-duplication.** An episode's fingerprint is the sha1 of its state, action, task and first frames. Two
  downloads of one run, or a re-run of the same cfg and seed, give the same fingerprint, so the copy is dropped.
* **Writer.** It uses `il/vla_dataset.py` `write_episode(root, frames, meta)` plus `finalize(root)` when that
  module is there. That is LeRobot's own API, which writes LeRobot's current v3.0 layout with mp4 video. Tested
  here: our zips load back with its `load_check`. Otherwise (or with `--writer ours`) it uses our LeRobot v2.1
  writer:
  * `meta/info.json`, `meta/tasks.jsonl`, `meta/episodes.jsonl`, `meta/episodes_stats.jsonl`, `meta/stats.json`;
  * `data/chunk-000/episode_NNNNNN.parquet`, with columns `observation.state`, `action`, `timestamp`,
    `frame_index`, `episode_index`, `index`, `task_index`, `next.done` and `next.success`;
  * images as PNG under `images/observation.images.<cam>/episode_NNNNNN/` (the parquet column holds the path), or
    `--images video` for mp4 under `videos/`;
  * stats are mean, std, min and max per feature (images per channel in [0, 1], shape (3, 1, 1)).
* **Options.** `--only-success` drops the expert's failures. `merge_summary.json` records what was done.
* **One picture size per dataset.** Episodes with other cameras or image sizes (for example a 96 px smoke run in
  the same download folder) are left out and counted as `other_size_dropped`. `--cfg HASH` keeps only one preset.
* Merge each robot separately (it refuses a mix).

## 3. Throughput (ESTIMATES: nothing has run on Antioch)

| | Per run | 4 runs in parallel | 8 runs (2 batches of 4) |
|---|---|---|---|
| Episodes | 40 (cap; the budget guard stops earlier if Isaac is slower) | 160 | 320 |
| Frames x 3 cameras | SO-101 about 80 to 130 per episode, so about 4,000 | about 16,000 | about 32,000 |
| Wall clock | 2 to 4 min start-up (the first image build is longer), then up to 9 min generating | about 13 to 15 min | about 30 min |
| Session-hours | about 0.2 to 0.25 | about 1 | about 2 |
| Zip size | 224 px JPEG at about 5 to 8 KB a frame, so about 60 to 100 MB | 250 to 400 MB to download | |

How the estimate was made:
* A frame costs 12 physics steps of one env plus one render of three 224 px render products, a readback and
  three JPEG encodes. That is guessed at 40 to 90 ms on an RTX PRO 6000, so 5 to 12 s per 130-frame episode.
* The organisers' `reel_so101` run rendered 210 frames at 1080 px in a 33 s run, start-up included.
* Here, MuJoCo renders in software at about 0.5 s a frame, so local timing says nothing.
* After the smoke run (or the first real run), read the run's wall time and divide by `n`. Then set
  `episodes_per_run` so that `episodes x seconds-per-episode` is under about 480 s, and prep again.
* The run limit and the session limit are the real caps. Releasing sessions (section 4) matters more than K.

## 4. Antioch housekeeping
* **Runs.**
  * Watch them in the console (Scenarios, filter `data_a`), or with
    `uv run antioch scenario list --invocation-id ID --follow`.
  * Ctrl-C only detaches. To stop runs, use `uv run antioch scenario cancel --invocation-id ID` or
    `uv run antioch scenario cancel RUN_ID`.
  * Managed run sessions are released 5 idle minutes after the run.
* **Sessions you start yourself** (only for debugging: `uv run antioch session new`) stay up for 15 idle minutes.
  Always run `uv run antioch session list`, then `uv run antioch session release ID`.
* **Download without the tool.** `uv run antioch scenario download --invocation-id ID --output outputs\datagen`.
  For one run: `uv run antioch scenario download RUN_ID --output outputs\datagen\RUN_ID` (the cheat sheet,
  section 2). Or use the console's "Download artifacts" on each run page. Then `python -m cloud.datagen merge
  outputs\datagen --out datasets\vla_sim`.
* **Suite.** `uv run antioch suite run dq` runs only the smoke case (`c1`). The main generation uses
  `scenario run --set seed=...`, which expands to one run per seed. Workflows (Workflows Alpha) are not needed
  and are probably not enabled for this org.

## 5. Training on the result
See **docs/VLA.md**. The merged set is written by the same writer as `il/record_vla.py`'s datasets, with the
same features: `observation.images.top/front/wrist`, `observation.state`, `action` and the task. So the commands
there work with `--dataset datasets/vla_sim`:
```
python -m cloud.train.vla plan  --dataset datasets/vla_sim --policy smolvla --profile rtx3070   (prints the command)
python -m cloud.train.vla probe --dataset datasets/vla_sim --policy smolvla --profile rtx3070   (does it fit?)
python -m cloud.train.vla train --dataset datasets/vla_sim --policy smolvla --profile rtx3070
scripts\vla_finetune.bat datasets\vla_sim
```
These are taken from docs/VLA.md as it stood at 7:40 pm on 4 Dec. If the two docs disagree, docs/VLA.md wins.
Mix in real teleop episodes if there are any: the randomised sim cameras make the policy tolerant of re-mounted
poles, and the real images close the look gap.

## 6. Visibility caveat (read before running anything)
Every run in the "Alloy Robotics Hackathon" org (57 members, every team) is visible to all members: its name,
parameters, results, checks, logs and **artifacts**. Our runs say as little as possible:
* The scenario is `data_a` with tag `data`, in a project named after `--id-from` (`robot-loop`), or `sim-data`.
* The only parameters are `seed` and `cfg`, an 8-character hash. The task, robot and ranges travel inside the
  uploaded `src/datagen.json`.
* The only results are `n` (episodes) and `ok` (expert successes). There is one check, `d1`.
* Nothing is printed. An error shows only its type and our file:line, unless you add `+v`.

**The images are downloadable by every other team.** Each zip holds:
* the synthetic camera frames;
* the instruction text, which reveals the task;
* the full randomisation draw;
* the expert's joint commands.

That is acceptable for synthetic data, but it does show what we are training. As with the LR Mate package
(docs/ANTIOCH_LRMATE.md section 1), assume the uploaded source (`vendor/robot_lab`, including the SO-101 expert
bank) is visible too. Nothing here reads, asks for or stores a key or an org Secret. You sign in yourself.

No project file? In an empty folder:
```
uv init --bare --python ">=3.12,<3.13"
uv add "antioch-sim[isaac-sim]==0.5.748"
uv run antioch init
```
Then use that `antioch.yaml` with `--id-from`.

## 7. Fallback: the same randomised data locally (MuJoCo, the RTX 3070 desktop)
If Antioch is slow, queued or not allowed, generate the same randomisation, experts, recording and zip format with
the MuJoCo stand-in:
```
scripts\antioch_datagen_local.bat 8 6
```
This makes 8 runs x 40 episodes on 6 worker processes and writes `outputs\datagen_local\HASH\part_<seed>.zip`.
It then merges them into `datasets\vla_sim_local`.

Or directly: `python -m cloud.datagen local --runs 8 --workers 6 [--robot lrmate] [--challenge ID] [--episodes K]
[--image-size 256]`.
* On a GPU desktop MuJoCo renders in milliseconds, so expect roughly 1 to 3 s per episode per worker. That is
  an estimate.
* The pictures are MuJoCo's (less realistic than Isaac), but the camera poses, lights, colours and distractors
  are randomised exactly as on Antioch.
* It can be merged with Antioch zips of the same robot.

## 8. Files
| File | What |
|---|---|
| `cloud/datagen/task.json` | THE file to edit: robot, challenge, sizes, randomisation ranges, smoke settings |
| `cloud/datagen/config.py` | task -> presets (hashes); SO-101 expert bank (laptop only) |
| `cloud/datagen/randomise.py`, `tasks.py` | the per-episode draw and camera maths; instructions and goal check |
| `cloud/datagen/episodes.py`, `raw.py` | the engine-neutral loop with time budget; the zip format |
| `cloud/datagen/engine_mujoco.py` | local stand-in engines (SO-101, LR Mate), also the fallback |
| `cloud/datagen/engine_isaac.py` | Isaac Sim engines (UNTESTED against Isaac) |
| `cloud/datagen/scenario_impl.py`, `antioch_project/` | the quiet scenario body; `antioch.yaml` template, Dockerfile (`FROM antioch-engine/isaac-sim-6.0.1:0.5.748`), pyproject, `src/scenarios.py` |
| `cloud/datagen/prep.py`, `merge.py`, `__main__.py` | `prep`, `run`, `download`, `merge`, `local`, `task` |
| `scripts/antioch_datagen_{prep,run,merge,local}.bat` | Windows entry points |
| `tests/test_datagen.py` | 17 tests, about 45 s on an idle machine (MuJoCo renders in software here) |

## 9. Risks
* **Untested in Isaac.** The most likely breaks are:
  * the replicator render product and annotator calls;
  * finding the SO-101 gripper link prim (`gripper_link`, else `gripper`);
  * our material binding over `DynamicCuboid`'s own material (the cube shade may not show);
  * `UsdGeom.Imageable.MakeInvisible` on the distractors.

  * the replicator annotator may hand back the PREVIOUS render (one frame, 0.1 s, late). If the images look
    late, replace `self.render()` in `IsaacCams._grab_rep` with `rep.orchestrator.step(rt_subframes=1)`.

  All of them are in `cloud/datagen/engine_isaac.py`. The engine has been tested only against stub Isaac
  modules on a real usd-core stage: cameras, parenting, lights, materials, distractors and the episode loop.
  Run the smoke cfg with `--verbose-errors` first.
* **Physics differences.** The SO-101 keyframes were recorded in MuJoCo with the organisers' motor model, and
  Isaac's PhysX grasp differs. `ok` may be lower on Antioch. Each episode's `success` label is honest, so use
  `merge --only-success` if needed.
* **Artifact size.** We have not found a documented artifact size limit. A run's zip is estimated at 60 to
  100 MB (`reel_so101` uploaded a 12.6 MB frames.zip). If the upload fails, lower `episodes_per_run` or
  `image_size`.
* **The budget guard** uses the slowest episode so far. A first episode slowed by shader compilation makes it
  cautious, which is safe.
* **Visibility.** See section 6.
* **The LR Mate's cube.** With the default 42 mm cup, only the blue cube seals, and `cube: auto` picks the
  largest cube that seals. A spec asking for red then gets blue episodes. For `sort` and `stack` the LR Mate
  follows its plan's own assignment and order (for example green on blue, then red on green), not the spec's. The
  instruction always matches what the expert actually did.
