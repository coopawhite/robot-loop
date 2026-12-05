---
name: arm-loop-test
description: Use when Alastair wants the real FANUC arm to run unattended, stack and unstack cycles, a loop test, a learning run, or a batch of attempts that resets itself.
---

# Run an unattended loop on the real arm

In an unattended stack loop, the arm builds the tower and takes it down again, cycle after cycle, without waiting for a yes. Run one only after an attended stack run of the same policy built the tower (`arm-manual-test`).

**You never start an unattended run.** Prepare everything, then give Alastair the exact command to paste into his own terminal. He starts it and stays with the e-stop in reach.

Every command here is one line, runs from `~/robot-loop` in PowerShell, and works the same in a Unix shell.

## Before the run

1. Run the `arm-update` skill.
2. Ask Alastair to confirm the same checks as in `arm-manual-test`, and check that `calibration/robot.json` has a `park` pose.
3. Ask him to stand each of the four bricks upright on its own free spot, with the stack spot empty and the arm clear. Run `uv run python -m robot_loop.cmd.look --cameras 1,2` and check that it sees two `khaki_tall_2x4` and two `yellow_2x4`.
4. Use `policies/v0.json`. Run v0 until real attempts train the next version. Alastair, as the operator, chose to run sim-trained policies on the real arm too, so load one when he names it. Choose the suite:
   - `learn` explores small random corrections, which is what training needs. Stack steps above the bottom level never explore.
   - `test` explores nothing, which measures a version.

   `--n` is the number of cycles, and each cycle is one stack run and one unstack run.
5. Make sure no stop file is left over by running `uv run python -c "import pathlib; pathlib.Path('runs/robot/STOP').unlink(missing_ok=True)"`.
6. Write down the start time in UTC with `uv run python -c "import datetime; print(datetime.datetime.now(datetime.UTC).isoformat(timespec='minutes'))"`.

## The run

Give Alastair this command, with the suite and cycles filled in:

`uv run python -m robot_loop.cmd.run_robot --policy policies/v0.json --suite learn --n 5 --task stack --auto --address 192.168.1.10 --calibration calibration/robot.json --cameras 1,2`

It asks once for Enter to start. It then looks once and checks the cell: every brick of the tower is seen the right number of times, every brick is on the sheet, no two bricks are closer than 80 mm, and the stack spot is clear for a stack run or holds the full tower for an unstack run. It prints one line per problem. It stops before moving only when something is on the stack spot before a stack run, and then Alastair clears the spot and starts the run again. For any other problem, such as a missing brick or two bricks close together, it says so and starts anyway, because a step that needs a missing brick stops cleanly. Read the lines to Alastair. Once the check passes, it prints one line per step with its level, brick and outcome. Before each step it checks that the controller is ready. It moves the empty cup to the park pose after every step, before the cameras look.

The cameras report every top at a whole brick's height, so the run judges a brick onto a brick `not_seated` only when the cup let it go more than 6 mm from the brick under it, and then picks it up and sets it down on that brick once. A brick left on its studs closer than that is judged `placed` and the next brick goes on top of it. Ask Alastair to watch each brick land, and each reseat. If one isn't sitting flat, create the stop file, and after the run label that step with `uv run python -m robot_loop.cmd.relabel ID place_offset --by operator --outcome not_seated --from r2`, taking the ID from the end of that step's `published raw/robot/DATE/ID/` line.

When a look can't find the tower or the next brick of a stack run, the run looks twice more. If the looks still don't show them, it plans the step from what it remembers: the tower it built and where it last saw each loose brick. It prints `planned from the remembered cell` and goes on. It pauses and asks for a reset in three cases: when the controller needs attention, when the cameras see something on the stack spot higher than the tower the run built (or an unstack run can't find its next brick), and after three steps in a row fail. For a reset, he takes any part tower down by hand, stands the four bricks on the free spots again, and presses Enter. The next cycle then starts from an empty stack spot. Typing `q` ends the run.

When a camera gives no picture of the sheet, the run prints `Camera problem:` with the camera's name and looks again three times, 2 s apart. If that happens after a step's moves, the step stays unjudged, is never published, and the cycle goes on: the next look counts it as placed when the tower shows it. If the camera is still out at the next look, the run stops with `Stopped:`. If the arm moved during that step, the run says so, and the cup may still hold a brick: Alastair runs `CUP_OFF.bat` from the arm kit to release it. The moves of an unjudged step are in `runs/robot/interrupted.jsonl`. Check that camera's cable and view, then start the run again.

## Forever mode

Forever mode needs no reset by hand and asks nothing, not even to start. Before each stack run it looks and resets the cell itself: it takes any tower or part tower down top first, and moves every brick on or near the stack spot, on another brick, or closer than 80 mm to another, to a random clear place on the sheet at Y 540 or less. Those steps are attempts with task `reset`. When the cameras miss bricks that the stack run before left on the stack spot, it takes those off first, top first and blind, gripping where each was let go, and stops doing so at the first one that isn't placed; watch these, because the cameras can't. A failed stack run goes straight to the next reset. Every move past the limit box is refused. When the controller isn't ready (TOUCH stopped, the deadman let go, an alarm) it waits, asking again every 5 s, and carries on once it's ready. It stops on the STOP file, when a camera is lost, or after 5 resets in a row that leave the cell unusable (one brick missing, an extra brick, or a brick it can't move).

Do the "Before the run" steps, except that the bricks may stand anywhere on the sheet. Then give Alastair one of these:

- One batch: `.venv\Scripts\python.exe -m robot_loop.cmd.run_robot --policy policies/v0.json --suite learn --n 5 --task stack --forever --address 192.168.1.10 --calibration calibration/robot.json --cameras 0,1`
- With restarts and the newest code: `.venv\Scripts\python.exe -m robot_loop.cmd.arm_forever --suite learn --runs 5 --cameras 0,1`. Each restart rebases onto `origin/main` (keeping the current code on a conflict) and runs 5 stack runs, and `runs/robot/forever.log` names the commit, the policy and its kind for each. Without `--policy` it takes the newest table policy and the newest network policy in `policies/` in turn, one per restart. A network policy needs PyTorch in `.venv`; without it the log shows a warning and the restart runs the table policy. `--policy` pins one policy.

The new moves to watch for: the cup picks bricks from the tower (tops up to 230.4 mm, as an unstack run does) and sets them on the plate at random places and angles, never further than Y 540.

## While it runs

- To stop it at the end of the current cycle, create the stop file with `uv run python -c "open('runs/robot/STOP', 'w').close()"`. You may do this yourself whenever Alastair asks or something looks wrong, because it never moves the arm. The run finishes the stack run and the unstack run it is in, then ends. To stop at once, Alastair presses the e-stop.
- Every few minutes, run `.venv\Scripts\python.exe -m robot_loop.cmd.report --from rows --root runs/robot --source robot --since START`, with the start time in place of START, and tell him the stack runs so far, the stack rate and the steps placed per policy version, table or network.

## After the run

The arm laptop has no R2 keys, so its attempts stay in `runs/robot/telemetry` until Paul publishes them. Each line is one PowerShell command, run in the robot-loop folder in the laptop's venv.

1. `python -c "import pathlib; pathlib.Path('runs/robot/STOP').unlink(missing_ok=True)"`
2. `python -m zipfile -c telemetry.zip runs\robot\telemetry`
3. Send `telemetry.zip` to Paul, on a USB stick or attached to a comment on the stack issue.
4. `Get-Content runs\robot\stops.jsonl -Tail 20` prints why the runs stopped or paused. Paste it on the stack issue with the results.
5. Until Paul has uploaded it, `python -m robot_loop.cmd.report --from rows --root runs/robot --source robot --since START` reads the results. Read him the `robot` rows: the stack rate per policy version and the steps placed at each level.
6. Comment on the stack issue with these: the policy file, the suite, the cycles, the stack rate, the main failure causes, and that `telemetry.zip` is with Paul.

## Training the next real version

Paul publishes the zip from his laptop and trains the next version from real attempts alone, in robot-loop on `main`:

1. `python3 -m zipfile -e telemetry.zip runs/arm/DATE`
2. `uv run python -m robot_loop.cmd.upload_bundles runs/arm/DATE/telemetry`. It skips the bundles R2 already holds (#140), so the whole folder can go up every time.
3. `uv run python -m robot_loop.cmd.train --from r2 --source robot --base policies/v0.json`
4. `uv run python -m robot_loop.cmd.report --from r2 --source robot`. With `--source robot` it reads only the arm's bundles, which takes seconds; without it, it reads every sim bundle in R2.

`docs/specs/pipeline.md`, under "Real attempts from the arm laptop", has the same steps with the key wrapper Paul's laptop uses.

Step 3 writes the next `policies/vN.json`, built on v0 from the `robot` attempts only, and its `trained_on` lists only `r2:robot`. On later rounds, `--base` is the newest version trained this way. Commit the new file in a pull request, and name it on the stack issue before any run uses it.
