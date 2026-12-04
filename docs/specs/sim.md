# Simulation

The simulation runs on Antioch, with Isaac Sim 6.0.1 on one cloud GPU. The account allows one session at a time, so each scenario packs many attempts into one run and saves them all as one artifact.

The scenarios build on each other. Each one is done when its checks pass in a recorded run.

## 1. `lrmate_model_check`

Imports `vendor/lr_mate_starter/cell_model/urdf/lrmate200ic5l_cell.urdf` with a fixed base and position drives, moves through a set of joint poses, and saves a picture.

- The articulation has six named revolute joints.
- Each joint reaches its commanded angle within 0.01 rad.
- At the zero pose, `cup_tip` matches the URDF's forward kinematics within 1 mm.
- The plate top sits at WORLD Z = -330 mm.
- A picture from `cam_a_optical` shows the arm.

## 2. `lrmate_touch_moves`

Adds the TOUCH contract: a simulated `move(x, y, height, cup, angle)` that solves inverse kinematics with the tool pointing straight down and moves in a straight line.

- A 100 mm square in X and Y returns to its start within 1 mm.
- A target outside the limit box answers `rejected`.
- A target inside the box but out of reach answers `timeout`.

## 3. `lrmate_pick_place`

Adds blocks sized from the handover's block table, suction as a rule (the block attaches when the cup lip lands within its cup room on a flat top face), and both fixed cameras rendering at 1920 x 1080.

- A cube placed under the cup is picked and placed with outcome `placed`.
- A cube with the cup landing outside its cup room gives `not_lifted`.

## 4. `lrmate_batch`

Runs `robot_loop.application.attempt.attempt` through the simulated body for N randomised attempts: block kind, colour, pose, lighting, camera offset and a hidden camera error. Writes one episode row per attempt and uploads the file as the run's artifact.

- 200 attempts complete in one run.
- Every row passes the episode-log checks.
