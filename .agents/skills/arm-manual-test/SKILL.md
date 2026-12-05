---
name: arm-manual-test
description: Use when Alastair wants to run attended or manual tests on the real FANUC arm, a stack or unstack run, a baseline, air picks, or to try a new policy version one step at a time.
---

# Run an attended test on the real arm

In an attended run, the arm waits for Alastair's `yes` before every step, and he confirms or corrects the judged outcome after it. Use this to check a new policy, new code or a new calibration before any unattended run.

**You start the arm only when Alastair asks you to in this session**, with the controller in T1 and Alastair at the pendant holding the deadman and the e-stop in reach. Then you may run the commands below and read the controller yourself. Otherwise, prepare everything and give him the exact command to paste into his own terminal.

Every command here is one line, runs from `~/robot-loop` in PowerShell, and works the same in a Unix shell.

## Before the run

1. Run the `arm-update` skill, so the code is current and its tests pass.
2. Ask Alastair to confirm each of these, and wait for a yes to all:
   - The e-stop is in reach and released.
   - TOUCH2 is running on the controller, and the laptop's cable is in the controller (laptop 192.168.1.20, controller 192.168.1.10).
   - Both webcams are on their poles and see the whole marker sheet. Camera A is device 1 and camera B is device 2.
   - Nothing is on the sheet but the bricks for this run.
3. Open `calibration/robot.json` and check it has a `stack` spot, four `targets` (the free spots) and a `park` pose. Tell Alastair where each one is in robot WORLD x and y. If any is missing, stop and follow `docs/workstreams/arm.md`.
4. Use `policies/v0.json`. Run v0 until real attempts train the next version. Alastair, as the operator, chose to run sim-trained policies on the real arm too, so load one when he names it. A version trained only on real attempts replaces it when the learning owner names it on the stack issue.
5. Check the cameras without touching the arm. Run `uv run python -m robot_loop.cmd.look --cameras 1,2`. It must list each brick on the sheet by kind, `khaki_tall_2x4` or `yellow_2x4`, with a sensible position. If it lists none, or lists other kinds, stop: the perception code on this laptop can't see the stack bricks yet.
6. Write down the start time in UTC with `uv run python -c "import datetime; print(datetime.datetime.now(datetime.UTC).isoformat(timespec='minutes'))"`. The report after the run needs it.

## A stack run

A stack run builds the tower at the stack spot from bricks standing on the free spots: the two khaki tall bricks first, then the two yellow bricks.

1. Ask Alastair to stand each of the four bricks upright on its own free spot, with the stack spot empty. Run `look` again and check that it sees all four.

   Before the first move, the run looks once and checks the cell: every brick of the tower is seen the right number of times, every brick is on the sheet, no two bricks are closer than 80 mm, and the stack spot is clear for a stack run or holds the full tower for an unstack run. It prints one line per problem, such as `Missing: yellow_2x4 (saw 1 of 2)` or `Something is on the stack spot: khaki_tall_2x4 at (-329, 377)`. Read each line to Alastair. He fixes the bricks and presses Enter to look again, or types `q` to stop. The arm doesn't move until the check passes.
2. Give him this command:

   `uv run python -m robot_loop.cmd.run_robot --policy policies/v0.json --suite test --task stack --address 192.168.1.10 --calibration calibration/robot.json --cameras 1,2`

3. Tell him what he will see. For each step it prints the brick it found, where it goes, the correction and the moves:
   - It rises to carry height and drops to hover.
   - It grips, rises, carries, and lets go.
   - On a brick, it lets go 7.8 mm above the studs and then pushes the brick home, 3 mm below its seated top.
   - It rises, then moves the empty cup to the park pose clear of both cameras before they look.

   He types `yes` to move, or anything else to stop. After the moves it prints the judged outcome. He presses Enter to accept it, or types the true outcome, then optionally a cause and a note, such as `not_seated place_offset one end on the studs`.

   The cameras report every top at a whole brick's height, so the judge can't see a brick resting on its studs or tipped with one end seated. Before he presses Enter after a step onto a brick, ask him to look at the brick from the side. If it isn't sitting flat on the brick below, he types `not_seated place_offset` and a note on which end is up. A step judged `not_seated`, by him or by the judge when the cup let go more than 6 mm from the brick under it, is followed once by a reseat: the run prints its moves (grip the brick where the cup let it go, lift it about 10 mm, move it over the brick under it, let go, push) and waits for `yes` again. The outcomes are `placed`, `not_lifted`, `dropped`, `not_seated` and `move_failed`. The causes are listed in `docs/specs/episode-log.md`. When a step isn't `placed` and he gave no cause, the run asks for one and offers the judge's suggestion, such as `seal_fail` for `not_lifted`. He presses Enter to accept it, or types the cause he saw.
4. The run ends when the tower stands, prints `Stack run finished`, and says how many steps were placed.
5. When a camera gives no picture of the sheet, the run prints `Camera problem:` with the camera's name and waits. Ask Alastair to check that nothing blocks that camera's view, then press Enter to look again. If the camera's cable came out, he types `q` and starts the run again after plugging it back in, because the program doesn't reopen a camera. When the run stops after the arm moved, it prints that the cup may still hold a brick. Then he runs `CUP_OFF.bat` from the arm kit to release it before touching the table.
6. When a look can't find the tower or the next brick, the run looks twice more, then plans the step from the tower it built and where it last saw each loose brick, and prints `planned from the remembered cell`. Check the brick it names is really there before he types `yes`. The run stops early with `Stack run stopped:` and a reason when the cameras see something on the stack spot higher than the tower the run built, when three steps in a row fail, or when he answers anything but `yes`. Then ask him to take any part tower down by hand and stand the bricks on the free spots again. Start the run again from the first step of this section.

## An unstack run

An unstack run takes a full tower down, one brick at a time, onto the free spots. Run one after a stack run that finished, with the tower still standing and the free spots clear:

`uv run python -m robot_loop.cmd.run_robot --policy policies/v0.json --suite test --task unstack --address 192.168.1.10 --calibration calibration/robot.json --cameras 1,2`

It asks and judges the same way as a stack run.

## A single-brick place run

For a baseline or an air pick, leave out `--task`. Each attempt then moves one brick to a free spot:

`uv run python -m robot_loop.cmd.run_robot --policy policies/v0.json --suite test --address 192.168.1.10 --calibration calibration/robot.json --cameras 1,2`

The `test` suite is 10 attempts with no exploration. For an air pick, add `--n 1` and ask him to watch that the cup stops over the brick's centre.

## After the run

The arm laptop has no R2 keys, so its attempts stay in `runs/robot/telemetry` until Paul publishes them. Each line is one PowerShell command, run in the robot-loop folder in the laptop's venv.

1. Ask him to paste the last lines it printed.
2. `python -m zipfile -c telemetry.zip runs\robot\telemetry`
3. Send `telemetry.zip` to Paul, on a USB stick or attached to a comment on the stack issue.
4. Until Paul has uploaded it, `python -m robot_loop.cmd.report --from rows --root runs/robot --source robot --since START` reads the results. Put the start time in place of START, and read him the `robot` rows.
5. Comment on the stack issue: the policy file, the steps, how many were placed, the stack rate, and anything the arm did that the code didn't expect.

## Training the next real version

Paul publishes the zip from his laptop and trains the next version from real attempts alone, in robot-loop on `main`:

1. `python3 -m zipfile -e telemetry.zip runs/arm/DATE`
2. `uv run python -m robot_loop.cmd.upload_bundles runs/arm/DATE/telemetry`. It skips the bundles R2 already holds (#140), so the whole folder can go up every time.
3. `uv run python -m robot_loop.cmd.train --from r2 --source robot --base policies/v0.json`
4. `uv run python -m robot_loop.cmd.report --from r2 --source robot`. With `--source robot` it reads only the arm's bundles, which takes seconds; without it, it reads every sim bundle in R2.

`docs/specs/pipeline.md`, under "Real attempts from the arm laptop", has the same steps with the key wrapper Paul's laptop uses.

Step 3 writes the next `policies/vN.json`, built on v0 from the `robot` attempts only, and its `trained_on` lists only `r2:robot`. On later rounds, `--base` is the newest version trained this way. Commit the new file in a pull request, and name it on the stack issue before any run uses it.
