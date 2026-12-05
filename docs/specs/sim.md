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

## 2. `lrmate_touch_moves`

Adds the TOUCH contract: a simulated `move(x, y, height, cup, angle)` that solves inverse kinematics with the tool pointing straight down and moves in a straight line.

- A 100 mm square in X and Y returns to its start within 1 mm.
- A target outside the limit box answers `rejected`.
- A target inside the box but out of reach answers `timeout`.

## 3. `lrmate_pick_place`

Adds the bricks from `blocks.json`, suction as a rule, and both fixed cameras rendering at 1920 x 1080.

The suction rule, `grips` in `robot_loop/adapters/isaac/touch.py`, grips the highest brick whose flat top the 42 mm lip lands on, tilted no more than 5 degrees, within the plunger's 35 mm travel, and within that brick's cup room. The cup room is an ellipse in the brick's own frame: `cup_room_along_mm` along its long side and `cup_room_across_mm` across it, each read from `blocks.json` and falling back to its `cup_room_mm`. Unless `STUD_TOP_SEALS` is set, the lip also fails to grip when it lands on one of the brick's end studs. `rl_train`'s one-step episodes use the same cup room.

Until the suction test in #21 is recorded, these are defaults, not measurements: 10.2 mm of cup room both ways (the CAD's room across the brick, from `cad/parts.json`), a stud top under the lip breaks the seal, a gripped brick never drops in a fast move, and the studs seat at `SimBody`'s release height. The test's cup room along and across goes into `blocks.json`, its stud-top answer into `STUD_TOP_SEALS`, and its seating press into the policy's `press`.

- A yellow brick placed under the cup is picked and placed with outcome `placed`.
- A khaki brick with the cup landing 12 mm off its centre, outside its 10.2 mm cup room, gives `not_lifted`.

## 4. `lrmate_batch`

Runs a batch through the simulated body and uploads every step's bundle and the episode rows as the run's artifact. `camera_model` picks how the cameras see. `look` names each brick from `blocks.json` either way, so the learner reads each twin's own true pose.

With `camera_model=constant`, the default, the body hides a camera error from the cameras: a random direction, with a size between the smallest and largest marker-to-cup bias in `cell/noise_model.json` (7.7 to 12.2 mm), plus that file's per-camera noise on each look. The cup sits on the flange, and `move` sends the target itself.

With `camera_model=calibrated`, the seed draws the batch's sight, `robot_loop.domain.camera.draw`, once, so one batch looks like one calibration. `look` puts each brick's top through it, by the same route as the real vision:

- Each camera really sits off its file in `calibration/cameras/` by the extrinsic noise in `cell/noise_model.json` (5 mm, 0.3 degrees) and has its own lens (fx 1330 to 1470 px, centre within 20 px, k1 within ±0.1).
- Its homography from pixels to the plate is fitted to the sheet markers' corners as it really sees them, with 0.7 px of corner noise. The top's pixel goes through it onto the plate and is lifted to the top's height from where the camera's file puts the lens, as `lift` does on the arm.
- The sheet is registered off by what is left after #84's correction, from `sheet2robot` in the noise model: shifted by 1.3 mm in each of x and y (one sigma), turned by 0.2 degrees (one sigma) and scaled by 0.994 to 1.002 about its centre.
- Each camera has its own bias of 0 to 3 mm, and noise of 1.0 mm on each look, the real looks' scatter in session 124350 (`lrmate_replay`, #142). When the cup's lip lies within its 21 mm radius of the line from a camera to the brick's top, that camera sees the brick 15 to 40 mm off half the time. A cup at carry height straight above a brick stays out of the line. The two cameras are averaged.
- The error comes out at about 2 mm (median; 4 mm at the 90th percentile), like the 0.7 to 2.4 mm residuals #84 left on the arm. Within a batch it changes by 1 to 3 mm with where the brick is and its top, and the cameras disagree by about 2 mm.
- The sim's cup sits off the flange axis like the arm's. `move` aims the flange with `flange_for` and `cup_offset_mm` from `calibration/robot.json`, as the real body does, and checks the limit box on that flange. The seed draws where the cup really sits: the measured offset plus 0.5 mm per axis (one sigma), how closely the fits on #58 agree. So the cup lands within about 0.5 to 1 mm of its target, off in a direction that turns with the wrist.
- The cup lifts a brick only when its lip presses at least 6 mm below the brick's top: the real cup left bricks at a 5 mm press (#83) and lifted every one at 10 mm (#37). So the batch grips with `grip_press_mm` from `calibration/robot.json`, 12 mm, as the real body does, and refuses a calibration that presses less than 6 mm. Without `camera_model=calibrated`, it grips 5 mm into the top, and any lip from 35 mm below the top to 2 mm above it lifts, as before.

- With `task=place`, it runs N single-brick attempts, each with a random brick, pose, lighting and camera offset, all kept on the sheet.
- With `task=stack`, it runs N cycles of a stack run followed by an unstack run through `run_cycles`, from the bricks standing on the free spots in `calibration/robot.json`, around its stack spot. It scatters the bricks and varies the lighting and camera offset at the start and whenever a run stops early. It reports the stack rate and the steps placed at each level.
- `look` reports every brick on the table that no other brick hides. Each step records the true pose of every brick.
- The cup drives a gripped brick as a kinematic body. The held brick never goes below the stud tops of a brick under it, and the cup releases it 0.5 mm above them, so gravity and the contact offsets decide whether it seats.
- Every step is published as a row, and every row passes the episode-log checks.

## 5. `rl_train`

Trains the network policy in `robot_loop/adapters/net_policy.py` on one-step stack episodes from `robot_loop/adapters/isaac/fast.py`, which skip the arm's motion. Each episode picks a random level, stands the bricks below it where the policy itself places the bottom brick, and stands the next brick near a free spot or anywhere on the sheet clear of the stack spot. Every brick above level 0 sits on that base, offset from it only by random jitter with a standard deviation of 1 mm and 1 degree. The cameras see the next brick with a camera error of 8 to 12 mm, pointing within 10 degrees of the mean direction of the measured marker-to-cup bias in `cell/noise_model.json`, plus the per-camera noise. The policy's pick correction decides whether the cup grips, by the cup-room rule. A gripped brick is set where the grip offset carries it, at the height `SimBody` lets it go over the tower, and the physics decides whether it seats. The judge scores the step from what the cameras see.

- The policy file fits in 500 kB.
- After training, the mean policy places more test steps than version 0 does, on the same seeds.
- The run uploads `v<N>.pt`, `v<N>.json`, the training curve and every episode as artifacts.

## 6. `rl_stack_eval`

Runs the full arm through one stack run and one unstack run per cycle, with version 0, with each table policy file in `tables`, and with a network policy file, or with an untrained network when `policy` is `untrained`. In each cycle both versions start from the layout, camera error and look noise drawn from `seed * 1000 + cycle`, with no exploration.

- Every version runs every cycle.
- It reports each version's stack rate and the steps placed at each level.
- The network policy stacks at least as often as version 0.

## 7. `lrmate_replay`

Replays real-arm steps from a setups file, `sim/replays/SESSION.json` by default, which `robot_loop.cmd.replay setups` writes from a session in R2 and robot attempts. Each step stands the bricks where the real ones were, by `set_scene`: where the cameras saw them before the step, or for a session's first step, where its label's flange and the measured cup put it. A robot attempt's picked brick stands where it was picked and the rest where the cameras saw them afterwards; its moves become cup targets by what the tool readbacks show they were, and an attempt whose readbacks, moved brick or kinds can't be told apart is left out. It then sends the moves that put the sim's flange where the real flange went, with the suction on and off where the real one was. Each of `draws` draws opts in to `camera_model=calibrated` with its own seed.

- Every step replays in every draw.
- Every shuffle step lifts in the sim, as it did on the arm.
- It reports each gap's mean, sd and max: the cup at the grip against the real flange plus the measured cup offset, the sim's seen brick against the real one, the sim's brick against the real seen brick, the sim's camera error against the real one, and whether lift and move answers agree. The steps and gaps are the `results.json` artifact.
