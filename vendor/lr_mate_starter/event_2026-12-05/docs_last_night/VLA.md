# Vision-language-action (VLA) training: SmolVLA and ACT with images

Built Friday 4 December 2026 (evening) for the hackathon on Saturday 5 December.
**Sim only.  No learned policy has moved any robot, and nothing here can send to one** (see "Safety").

Until tonight every demo in the kit was state-only (no images), which is why SmolVLA was never trained.
This adds an image + language demo recorder for both sims, a LeRobot dataset writer with a stable schema,
launchers for SmolVLA and ACT-with-images on each machine we have, a closed-loop evaluator in the SO-101 sim
with the challenge scoring, and a shadow-mode wrapper for the real arm.

## What is real and what is estimated

| Item | Status |
|---|---|
| Image demo recorder, SO-101 and LR Mate (`il/record_vla.py`) | **ran here**: datasets below, loaded back with `LeRobotDataset` |
| Camera / light / colour randomisation per episode, true camera poses stored | **ran here** (`il/vla_scene.py`; bounds checked in `tests/test_vla.py`) |
| Action convention closes the loop (record, then replay the recorded actions through `il.eval_vla`) | **ran here**: the cube lands on the pad again (`test_so101_record_then_replay_closed_loop`) |
| LeRobot dataset format (lerobot 0.7.0, codebase v3.0, AV1 mp4 video) | **ran here** with LeRobot's own writer |
| ACT with images, trained on CPU here, evaluated closed loop | **ran here**, small model, low resolution: numbers in "Results here" |
| SmolVLA: one CPU forward/backward/optimiser step on our dataset from `lerobot/smolvla_base` | see "Results here" |
| SmolVLA / ACT on the RTX 3070, 4090, A100, MacBook | **not run**: commands are exact, times and memory are ESTIMATES unless marked DOCUMENTED |
| The SmolVLA 20k-step A100 time (~4 h at batch 64) | DOCUMENTED (LeRobot SmolVLA docs) |
| Whether SmolVLA fits the 3070's 8 GB at batch 8 | ESTIMATE; `probe` checks it on the card in two minutes, and the overnight run falls back to ACT if not |

## The pieces

| File | What |
|---|---|
| `il/record_vla.py` | runs the scripted experts and records images, state, action, instruction, success |
| `il/vla_scene.py` | instruction templates, camera / light / colour randomisation, true camera poses |
| `il/vla_dataset.py` | the dataset writer (`write_episode`, `finalize`, `load_check`, `schema`) |
| `il/eval_vla.py` | closed-loop evaluation of a LeRobot checkpoint in the SO-101 sim, challenge scoring |
| `il/vla_shadow.py` | shadow mode for the real arm: proposes and logs, never sends |
| `cloud/train/vla.py` | `plan`, `train` (resumes), `probe`, `smoke`, `overnight`, `finetune` |
| `scripts\vla_overnight.bat`, `scripts\vla_finetune.bat` | tonight and Saturday on the RTX 3070 desktops |
| `tests/test_vla.py` | under a minute; LeRobot parts skip if lerobot is missing |

## Recording

```
MUJOCO_GL=egl python -m il.record_vla --robot so101 --task red green blue --episodes 20 --out datasets/vla_so101 --check
MUJOCO_GL=egl python -m il.record_vla --robot lrmate --task pad:red sort --episodes 20 --out datasets/vla_lrmate --check
python -m il.record_vla --robot so101 --preset generic --episodes 400 --workers 6          (overnight mix)
python -m il.record_vla --robot so101 --task "put the red cube on the pad" --episodes 30 --randomise heavy
```
(On Windows leave out `MUJOCO_GL=egl`.)

* `--task` takes task keys or plain instructions: `pad:<colour>` (or just `red`), `zone:<colour>:<left|right|front>`
  (SO-101), `stack:<top>:<bottom>`, `sort2` (SO-101: red left, green right), `sort` and `tower` (LR Mate).
  `--episodes` is per task; with `--preset generic` it is the total, round-robin over the preset's tasks.
* Every episode gets a reworded instruction ("place the red block onto the target pad", "slide the blue cube
  over to the left zone", "build a stack: red on green", ...; `--canonical` turns this off).
* Images: `top` and `wrist`, square, `--size 224` (or 256), at `--fps 10`.  `--render fast` (default: no shadows
  or anti-aliasing, ~6x faster with CPU rendering) is used for recording and evaluation alike; `--render full`
  keeps shadows.
* Failed expert episodes are left out unless `--keep-failures` (the summary lists them).
* LR Mate: the organisers' cube set (25 / 40 / 55 mm) cannot be sealed by the kit's 42 mm cup, so the recorder
  uses a 20 mm cup (`--cup`).  Its expert is `lab.hackathon.episode` (retries and re-looks included, so the
  demos contain recoveries).

### Camera randomisation (the cameras are re-mounted on the day)

Per episode, uniform in plus or minus (`--randomise default`; `heavy` doubles everything; `none` turns it off):

| | default | heavy |
|---|---|---|
| fixed cameras (top, front, cam_a, cam_b) position | 40 mm each axis | 80 mm |
| fixed cameras rotation | 6 deg about each axis | 12 deg |
| field of view | 5 % | 10 % |
| wrist camera mount position / rotation | 10 mm / 4 deg | 20 mm / 8 deg |
| light intensity / direction | 25 % / 15 deg | 50 % / 30 deg |
| image brightness / per-channel colour gain | 12 % / 5 % | 24 % / 10 % |
| table, floor (and LR Mate plate) colour | 0.06 per channel | 0.12 |

The TRUE camera poses after randomisation (world position mm, quaternion w x y z in MuJoCo's camera frame,
field of view, and for the wrist camera its mount offset on the gripper body) are stored per episode in
`meta/vla_episodes.jsonl` (`camera_poses`), with the offsets drawn (`randomisation`).

**Recommendation: make the wrist camera a primary input.**  It is bolted to the gripper, so its view of the
cube during the approach barely depends on how the poles of the fixed cameras were put back up on the day; the
fixed top camera then only has to say roughly where things are.  Both policies here get both cameras; if the
top camera turns out to be badly placed on the day, fine-tune with `--randomise heavy` data rather than
re-measuring it.

## Dataset schema (stable; the Antioch / Isaac Sim recorder writes the same)

```python
from il.vla_dataset import write_episode, finalize
for frames, meta in episodes:
    write_episode("datasets/my_set", frames, meta)   # creates the dataset on the first call (replaces the folder)
finalize("datasets/my_set")                          # once, at the end (flushes parquet, video and stats)
```
* `frames`: one dict per time step: `{"images": {"top": HxWx3 uint8, "wrist": HxWx3 uint8}, "state": [...],
  "action": [...]}`; every frame of a dataset has the same cameras and image size.
* `meta`: `{"robot": "so101" | "lrmate", "task": "<instruction>", "success": bool, "fps": 10, ...}` plus anything
  JSON-serialisable (seed, task_key, camera_poses, randomisation ...), all kept in `meta/vla_episodes.jsonl`.

| robot | observation.state | action |
|---|---|---|
| `so101` | `shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper` (the organisers' joint names), rad, measured | the same six, rad: the joint TARGET at the next frame (1/fps s ahead); replayed by moving the drive target linearly to it over that interval |
| `lrmate` | `cup_x, cup_y, cup_z` (mm, cell frame), `vacuum` (0/1), `j1..j6` (pendant deg) | `cup_x, cup_y, cup_z` at the next frame (mm), `vacuum` command (0/1) |

**Real camera footage (realcam) uses the same keys.**  `top` = the fixed camera on pole A (the one looking
down on the table; sim: the `top` camera, LR Mate `top`), `wrist` = the wrist camera.  Pole B, if recorded, is
`front`; but a dataset mixed with sim data must have exactly the cameras of the sim dataset (`top` + `wrist`),
so keep pole B in a separate real-only dataset, or leave it out of mixed ones.  State and action follow the
table above (SO-101 radians; LR Mate mm / pendant degrees, read from the controller), instruction in `task`,
success in `meta`.

LeRobot features: `observation.images.top`, `observation.images.wrist` (video), `observation.state`, `action`,
`next.success` (true on the last frame of a successful episode), and the instruction as LeRobot's `task`.
Our extra files: `meta/vla_schema.json` (the table above, cameras and sizes) and `meta/vla_episodes.jsonl`.
Load with `LeRobotDataset(repo_id, root=...)`; add `video_backend="pyav"` where torchcodec will not load
(this container).

## Training

ACT has **no language input**: on a multi-task dataset it cannot know which cube is meant, so use ACT on one
task (or a task-specific fine-tune) and SmolVLA for following instructions.

```
python -m cloud.train.vla plan  --dataset datasets/vla_so101 --policy smolvla --profile rtx3070   (prints the command)
python -m cloud.train.vla probe --dataset datasets/vla_so101 --policy smolvla --profile rtx3070   (10 real steps: fits?)
python -m cloud.train.vla train --dataset datasets/vla_so101 --policy smolvla --profile rtx3070   (runs; resumes)
python -m cloud.train.vla smoke --dataset datasets/vla_so101 --policy act|smolvla                (1 CPU step)
```

### (a) Rented GPU (A100 / 4090)

```
lerobot-train --dataset.repo_id=local/vla_so101 --dataset.root=datasets/vla_so101 --output_dir=outputs/vla_so101_smolvla \
  --job_name=vla_so101_smolvla --batch_size=64 --steps=20000 --save_freq=2000 --log_freq=50 --num_workers=8 \
  --dataset.image_transforms.enable=true --accelerator.mixed_precision=bf16 \
  --policy.path=lerobot/smolvla_base --policy.device=cuda --policy.push_to_hub=false \
  --policy.freeze_vision_encoder=true --policy.train_expert_only=true --policy.empty_cameras=1 \
  '--rename_map={"observation.images.top":"observation.images.camera1","observation.images.wrist":"observation.images.camera2"}'
```
A100: DOCUMENTED ~4 h for 20k steps at batch 64.  4090 (24 GB): `--profile rtx4090` = batch 32 with 2-step
gradient accumulation, ESTIMATE 5 to 6 h for 20k.  ACT with images: `--policy act`, batch 64, 60k steps,
ESTIMATE ~2 h on either.

### (b) The RTX 3070 desktops (8 GB)

`--profile rtx3070`:
* **SmolVLA**: batch 8 x 4 gradient accumulation (32 per optimiser step), bf16, frozen vision encoder, action
  expert only (SmolVLA's defaults), 8000 steps, checkpoint every 1000.  ESTIMATE: fits in ~6 to 7 GB and takes
  ~5 h.  Not verified on the card: `probe` runs 10 real steps first.
* **ACT with images** (ResNet-18 backbone, ~52M parameters): batch 16, bf16, 40k steps, checkpoint every 2000;
  ESTIMATE ~3 h; fits easily (an ESTIMATE too, but ACT trained on 11 GB cards with batch 8 in the ACT paper).

### (c) MacBook (Apple MPS)

`--profile mps`: fp32 (no bf16 autocast on MPS), ACT batch 8 for 20k steps (ESTIMATE ~4 h), SmolVLA batch 2 x
16 accumulation (ESTIMATE: slow, ~10 h for 3000 steps; use a 3070 instead).  If torchcodec will not load on
the Mac, add `--video-backend pyav`.

## Evaluation (closed loop, SO-101 sim)

```
MUJOCO_GL=egl python -m il.eval_vla --checkpoint outputs/vla_so101_act/checkpoints/last/pretrained_model \
   --robot so101 --task pad:red --n 20 --json outputs/eval_act.json
python -m il.eval_vla --checkpoint PATH --robot so101 --task "put the green cube on the pad" --n 10 \
   --rename-map '{"observation.images.top":"observation.images.camera1","observation.images.wrist":"observation.images.camera2"}'
```
Fresh seeds (100000 upwards, never the training seeds), the same randomisation as recording, success by the
expert's own goal check (placed, resting, let go), scored with `challenge/scoring.py` (success rate with a 95 %
Wilson interval, points, placement error).  The LR Mate is not evaluated closed loop yet (its policy outputs
cup positions, and the lab sim's controller would need a servo loop); use shadow mode on its sim feed.

## Safety: shadow mode on the real arm

```
python -m il.vla_shadow --checkpoint PATH --robot lrmate --source camera:0 --wrist camera:1 \
   --task "put the red cube on the pad" --state 400,0,150,0,0,0,0,0,-90,0 --seconds 60
```
* `il/vla_shadow.py` imports no robot link and has no send function.  It reads frames (sim, a camera, or a
  folder), runs the policy, logs every proposal to `runs/vla_shadow/<time>/proposals.jsonl` ("sent": false) and,
  for the LR Mate, writes a draft plan with `"source": "vla"` and checks it with realarm's own TOUCH validation.
* `--allow-policy-motion` here only prints the two commands Alastair runs himself
  (`python -m realarm dryrun PLAN`, then `python -m realarm run PLAN --real --allow-policy-motion`).  realarm's
  gates are unchanged: not an AI agent, a person at a real terminal, TOUCH validation clean, a passing dry run
  of the same plan, `--allow-policy-motion` on realarm itself (a `vla` plan is otherwise SHADOW there too), no
  STOP file, the live pre-check, and typing `run on robot`.  Under an AI agent, `--allow-policy-motion` is refused
  here as well.

## Tonight vs Saturday

Strategy: build everything that does not depend on the exact challenge tonight; spend Saturday fine-tuning on
the real task.

### Tonight: two desktops, one robot each

| | HP Z8 (Xeon Gold 6134, 8 cores, 32 GB, RTX 3070) | Dell (i7-12700, 12 cores / 20 threads, 16 GB, RTX 3070) |
|---|---|---|
| command | `scripts\vla_overnight.bat --robot so101` | `scripts\vla_overnight.bat --robot lrmate` |
| dataset | `datasets\vla_so101_generic`, 600 episodes (expert failures dropped), 15 tasks round-robin | `datasets\vla_lrmate_generic`, 600 episodes, 6 tasks |
| recording workers | 6 (cores - 2) | 8 (cores - 2, capped at one per 2 GB of RAM) |
| recording time | ESTIMATE ~1 to 2 h (the video encoder, one process, is the likely limit: guessed 3 to 10 s per episode) | ESTIMATE ~0.7 to 1.5 h (faster cores; LR Mate physics is cheaper) |
| disk | ~0.25 GB (AV1 video; 57 episodes were 21 MB here) | ~0.3 GB |
| then | 10-step SmolVLA probe; SmolVLA if it fits (ESTIMATE ~5 h), else ACT with images (ESTIMATE ~3 h) | same |
| RAM | episodes are held at most workers + 1 at a time (~40 MB each); training with 4 dataloader workers decoding video | same; fits 16 GB |

Recording estimates are extrapolated from this 2-core container (see "Results here"); on the desktops the
rendering runs on the GPU and costs almost nothing, so physics and the (single-process) video encoder set the
pace.  Both scripts resume: run the same command again after an interruption (recording is skipped when the
dataset is complete; training continues from `checkpoints\last`).  `--record-only` / `--train-only` split the
two stages; `--policy act` skips the SmolVLA probe.  Generic presets (`il/record_vla.py PRESETS`):
SO-101: each cube onto the pad, each cube into the left or right zone, red on green, green on blue, red-left /
green-right sort; LR Mate: each cube onto the pad, sort by colour into the zones, red on green, the 3-high tower.
"Hand over" is not in the presets (one arm).

### Saturday: fine-tune on the real task (and real footage)

```
scripts\vla_finetune.bat datasets\task_pad_red                     a dataset from il.record_vla or the Antioch datagen
scripts\vla_finetune.bat "put the red cube on the pad" so101        records 40 sim episodes of that task first
```
Starts from the overnight checkpoint (`outputs\vla_<robot>_generic_smolvla`, else `_act`), fine-tunes for
1200 SmolVLA / 6000 ACT steps (ESTIMATE 30 to 60 min on a 3070), then for the SO-101 runs `il.eval_vla` with the
challenge scoring on 10 fresh environments per task.

**Mix real episodes in, weighted higher.**  Real webcam episodes (realcam, through the same `write_episode`)
go into the fine-tuning dataset next to the task's sim episodes; write each real episode 3 times (weight 3;
`write_episode` takes the same frames again) so that, for example, 15 real + 40 sim episodes give real data
about half of the samples.  Keep the camera keys identical (`top`, `wrist`).

**Real vs sim check (offline, no robot).**  Before trusting a sim-trained policy near the arm, measure the gap
on recorded real episodes:
```
python -m il.eval_vla --checkpoint outputs\vla_so101_generic_smolvla\checkpoints\last\pretrained_model --offline datasets\real_pad_red --json outputs\gap_real.json
python -m il.eval_vla --checkpoint (same) --offline datasets\vla_task_so101 --json outputs\gap_sim.json
```
It runs the policy on every 5th recorded frame and compares its first predicted action with what was done:
mean absolute error per joint and in units of the action std (`mae_in_std`).  The sim-to-real gap number is
real `mae_in_std` minus sim `mae_in_std` on comparable tasks; a large gap says fine-tune on real footage first.

## What we can show at the hackathon

1. **The image dataset**: hundreds of randomised, language-labelled episodes from both sims, in LeRobot format,
   with the true camera pose of every episode (the same writer the Antioch datagen uses).
2. **A policy trained overnight on a 3070** (SmolVLA if it fit, otherwise ACT with images), and its closed-loop
   success in the SO-101 sim with a confidence interval, on seeds it never saw.
3. **Live shadow-mode proposals on the real arm's camera feed**: the policy watches the real cell, its proposed
   cup path and vacuum switching are logged and drawn up as a plan that realarm validates, and nothing moves
   unless Alastair takes the plan through realarm's gates himself.
4. Honest numbers: what ran, what is estimated, and the CPU results below.

## Results here (2-core container, no GPU, software rendering, 4 December evening)

All measured here, under heavy CPU contention (other agents' test suites were running on the same 2 cores).

| What | Result |
|---|---|
| `datasets/vla_so101`: SO-101, `pad:red`, `pad:green`, `pad:blue` x 20, 224 px, top + wrist, randomise default | 57 episodes kept (expert 57/57 successful; 3 jobs lost when a worker was killed for memory: fixed since by recycling workers), 5681 frames, 56 distinct instructions, 21 MB on disk, loads back with `LeRobotDataset` |
| recording speed, SO-101, 224 px, fast render, 2 workers | ~24 s wall per episode here (software rendering ~0.09 s per 224 px frame pair is most of it; physics + IK about 1 s per episode) |
| `datasets/vla_so101_red96`: `pad:red` x 20 at 96 px (for the CPU ACT test) | 20/20, 2544 frames, 554 s |
| `datasets/vla_lrmate`: LR Mate, `pad:red` and `sort` x 20, 224 px | 40/40 expert successes kept (20 + 20), 8413 frames, 24 distinct instructions, 19 MB, 573 s with 1 worker; loads back |
| record, then replay the recorded actions through `il.eval_vla` (same seed) | the cube lands on the pad (test) |
| SmolVLA: one forward / backward / AdamW step on CPU, from `lerobot/smolvla_base`, on `datasets/vla_so101` (rename top/wrist to camera1/camera2, one empty camera) | **ok**: loss 1.347, 450.0M parameters, 99.9M trained (action expert + state projection; vision frozen), 87 s including loading |
| ACT with images on CPU (small: dim 128, 2 encoder / 1 decoder layers, ResNet-18 ImageNet backbone; 12.7M parameters), batch 8, 96 px | 300 steps, 6 to 15 s per step while the machine was contended, 0.5 s per step once it was not (LeRobot's ACT learning rate 1e-5); L1 loss 0.87 (step 50), 0.77 (100), 0.58 (300).  Closed loop, `pad:red`, 5 fresh seeds, 96 px: **0/5 at steps 50, 100 and 300** (95 % CI 0 to 43 %; the cube was never moved).  Expected: 300 CPU steps on 20 demos is a pipeline test, not training; real training is the GPU runs above. |

The expert succeeded on every generic-preset task tried (one seed each, SO-101: the six zone moves, red on
green, green on blue, sort2; LR Mate: pad, sort, red on green, tower).

Speeds on the desktops are ESTIMATES: with GPU rendering a 224 px frame pair costs ~1 to 2 ms instead of
~90 ms, so an episode is ~1 to 2 s of CPU, and LeRobot's (single-process) AV1 video encoder becomes the limit.
