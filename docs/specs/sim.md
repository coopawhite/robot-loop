# Simulation

The simulation runs on Antioch, with Isaac Sim 6.0.1 on one cloud GPU. The account allows one session at a time, so each scenario packs many attempts into one run and saves them all as one artifact.

The scenarios build on each other. Each one is done when its checks pass in a recorded run.

## 1. `lrmate_model_check`

Imports `vendor/lr_mate_starter/event_2026-12-05/cell/urdf/lrmate200ic5l_cell.urdf` with a fixed base and position drives, moves through a set of joint poses, and saves a picture.

- The articulation has six named revolute joints.
- Each joint reaches its commanded angle within 0.01 rad.
- At the zero pose, `cup_tip` matches the URDF's forward kinematics within 1 mm.
- The plate top sits at WORLD Z = -330 mm.
- A picture from `cam_a_optical` shows the arm.

## 1b. `lrmate_cell_check`

Builds the measured cell from `vendor/lr_mate_starter/event_2026-12-05/`: the URDF in `cell/urdf/` with its 250.283 mm cup and a fixed base, cameras A and B at their poses in `calibration/cameras/`, and the four bricks in `blocks.json` from `cad/parts/`. Only the plate and the sheet collide with bricks.

- At the PR[21] joints from `cell/fk_check.json`, the cup tip lands on PR[21] within 1 mm.
- A tower of a D7 on a D7 with a D2 on top, and a D2 beside it, settle upright within 1 mm of where they were set.
- Both of the tower's joints seat on the studs: each brick's bottom ends within 1 mm of the top of the one below.
- Both cameras' pictures are saved, to compare by eye with `cell/validation/overlay_A.jpg` and `overlay_B.jpg`.

## 1c. `lrmate_look_check`

Draws the A3 marker sheet on the stage at `calibration/robot.json`'s sheet, from the markers' layout in `vision.py`, and gives the bricks colours that render as the real bricks read on camera. With `see()`, `SimBody.look` runs the real `make_vision` on both cameras' rendered frames, read through the camera files, and `vary` moves the cameras but keeps the light, as the real cameras' colour lock does.

- With the arm at the park pose, it lays random tables and towers on the free spots and the stack spot, moves both cameras up to 10 mm and 1 degree off their files, and looks.
- Both cameras see the sheet in every scene.
- Vision finds every visible brick and reports nothing else.
- Every brick is seen within 5 mm of its true x and y.
- It saves the first scene's pictures and `vision_noise.json`, each kind's measured bias, scatter and miss rate, which `run_fake --vision-noise` reads.

## 2. `lrmate_touch_moves`

Adds the TOUCH contract: a simulated `move(x, y, height, cup, angle)` that solves inverse kinematics with the tool pointing straight down and moves in a straight line.

- A 100 mm square in X and Y returns to its start within 1 mm.
- A target outside the limit box answers `rejected`.
- A target inside the box but out of reach answers `timeout`.

## 3. `lrmate_pick_place`

Adds the bricks from `blocks.json`, suction as a rule, and both fixed cameras rendering at 1920 x 1080.

The suction rule, `grips` in `robot_loop/adapters/isaac/touch.py`, grips the highest brick whose flat top the 42 mm lip lands on, tilted no more than 5 degrees, within the plunger's 35 mm travel, and within that brick's cup room. The cup room is an ellipse in the brick's own frame: `cup_room_along_mm` along its long side and `cup_room_across_mm` across it, each read from `blocks.json` and falling back to its `cup_room_mm`. Unless `STUD_TOP_SEALS` is set, the lip also fails to grip when it lands on one of the brick's end studs. `rl_train`'s one-step episodes use the same cup room. A kind with a `min_press` above 0 also needs the lip at least that far below its top; nominal kinds have 0, which allows the lip up to 2 mm above it.

Until the suction test in #21 is recorded, these are defaults, not measurements: 10.2 mm of cup room both ways (the CAD's room across the brick, from `cad/parts.json`), a stud top under the lip breaks the seal, a gripped brick never drops in a fast move, and the studs seat at `SimBody`'s release height. The test's cup room along and across goes into `blocks.json`, its stud-top answer into `STUD_TOP_SEALS`, and its seating press into the policy's `press`.

- A yellow brick placed under the cup is picked and placed with outcome `placed`.
- A khaki brick with the cup landing 12 mm off its centre, outside its 10.2 mm cup room, gives `not_lifted`.

## 4. `lrmate_batch`

Runs a batch through the simulated body and uploads every step's bundle and the episode rows as the run's artifact. The body hides a camera error from the cameras: a random direction, with a size between the smallest and largest marker-to-cup bias in `cell/noise_model.json` (7.7 to 12.2 mm), plus that file's per-camera noise on each look. With `camera=real` it hides the real arm's camera error instead: drawn once per batch from `real_arm.camera_bias_mm` and `camera_bias_sigma_mm` in the same file, with `look_noise_sigma_mm` on each look in x and y. Such a batch's id starts `sim-real-`, and its results name the camera. A batch on a regression-bank seed (`REGRESSION_SEEDS` in `robot_loop/domain/suite.py`) has `regression-` before that id, which keeps its attempts out of training and triage.

- With `task=place`, it runs N single-brick attempts, each with a random brick, pose, lighting and camera offset, all kept on the sheet.
- With `task=stack`, it runs N cycles of a stack run followed by an unstack run through `run_cycles`, from the bricks standing on the free spots in `calibration/robot.json`, around its stack spot. It lays the bricks out and varies the lighting and camera offset at the start and whenever a run stops early. It reports the stack rate and the steps placed at each level.
- `layout` sets where a stack run's bricks start, drawn from the seed so a seed always gives the same layouts. `jittered`, the default, moves each up to 20 mm and 30 degrees from its free spot. `fixed` stands them on the free spots, as every run before layouts did, and `anywhere` puts them anywhere on the sheet. With `jittered` or `anywhere`, every corner of each brick's footprint (128 by 64 mm for a 2x4, turned to its angle) lies inside both the sheet and the limit box, no footprint comes within 10 mm of another or of a tower on the stack spot, every centre is at least 80 mm from the others, and every cycle starts from a new layout.
- `look` reports every brick on the table that no other brick hides. Each step records the true pose of every brick.
- With `see=true`, `look` is the real vision on the rendered frames, as in `lrmate_look_check`, and every step ends at the park pose so the arm hides no brick.
- The cup drives a gripped brick as a kinematic body. The held brick never goes below the stud tops of a brick under it. On release, a brick whose centre is within 4.75 mm of the brick below, the CAD stud capture, is seated and centred on that brick. One further across that brick is released 0.5 mm above the studs, so it stays `not_seated`.
- Every step is published as a row, and every row passes the episode-log checks.
- It runs physics with Fabric on and PhysX on 0 CPU threads, which ran 0.95 s/step against 1.54 s/step with identical outcomes and poses on PR #131's A/B. `fabric=false` and `threads=-1` keep Isaac's own, and `device` picks cpu or cuda. It reports the physics device, whether Fabric is on and the thread count.
- It keeps each step's pictures in memory as 640 px thumbnails and writes no 1080p files.
- `policy` is a policy file's path, or a table policy's JSON itself, which `--rows` passes whole, so a candidate that isn't synced still runs.
- `physics=random`, the default, draws from `seed` alone, before the stage is built, each brick's mass at 0.85 to 1.15 times its `blocks.json` mass, the PLA static and dynamic friction at 0.8 to 1.2 times `cad/parts.json`'s 0.45 and 0.35 (dynamic no higher than static), and each brick's cup room along and across at 0.8 to 1.0 times its own. Before each grip it draws a fresh minimum press of 0 to 6 mm (#142) from the seed and the grip's number, so the planner's 5 mm press misses on about one grip in six and press-depth misses show up as a rate rather than a dead batch. `SimCell` sets the masses through each brick's `MassAPI` and the friction on its `PLA_physics` material, and the cup room and press on the kinds the suction rule reads. The results list the draw and every grip's press under `drawn_physics`. `physics=nominal` leaves the bricks as `blocks.json` and the CAD `.usda` files build them, writes nothing to the stage and draws nothing; batches from before this parameter ran nominal, so use it to reproduce them.

## 5. `rl_train`

Trains the network policy in `robot_loop/adapters/net_policy.py` on one-step stack episodes from `robot_loop/adapters/isaac/fast.py`, which skip the arm's motion. Each episode picks a random level, stands the bricks below it where the policy itself places the bottom brick, and stands the next brick near a free spot or anywhere on the sheet clear of the stack spot. Every brick above level 0 sits on that base, offset from it only by random jitter with a standard deviation of 1 mm and 1 degree. With `camera=servo`, the default, the cameras see the next brick with a camera error of 8 to 12 mm, pointing within 10 degrees of the mean direction of the measured marker-to-cup bias in `cell/noise_model.json`, plus the per-camera noise. With `camera=look`, they see it with no bias and the noise model's 1.3 mm sheet-to-robot offset as look noise. The policy's pick correction decides whether the cup grips, by the cup-room rule. A gripped brick is set where the grip offset carries it. Within 4.75 mm of the brick below it is seated on that brick; further across it, it is set at the height `SimBody` lets it go and left on the studs. The judge scores the step from what the cameras see.

- The policy file fits in 500 kB.
- After training, the mean policy places more test steps than version 0 does, on the same seeds.
- The run uploads `v<N>.pt`, `v<N>.json`, the training curve and every episode as artifacts.

## 6. `rl_stack_eval`

Runs the full arm through one stack run and one unstack run per cycle, with version 0, with each table policy file in `tables`, and with a network policy file, or with an untrained network when `policy` is `untrained`. In each cycle both versions start from the layout, camera error and look noise drawn from `seed * 1000 + cycle`, with no exploration.

- Every version runs every cycle.
- It reports each version's stack rate and the steps placed at each level.
- The network policy stacks at least as often as version 0.
- `physics` works as in `lrmate_batch`, with one draw of masses, friction and cup room for the whole run, reported under `drawn_physics`. Each cycle's grip presses come from `seed * 1000 + cycle`, so every version meets the same presses in a cycle. Evals from before this parameter ran nominal.
- The run uploads `bundles.tar.gz`, which holds each version's telemetry bundles, with their 640 px before and after pictures from both cameras, and its episode rows, under a folder named for the version.
