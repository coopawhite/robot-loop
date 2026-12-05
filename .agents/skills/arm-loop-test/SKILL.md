---
name: arm-loop-test
description: Use when Alastair wants the real FANUC arm to run unattended, a loop test, a learning run, or a batch of attempts that resets itself.
---

# Run an unattended loop on the real arm

In a loop run, the arm picks a block, places it on a free target, then picks it up again from there, attempt after attempt, without waiting for a yes. Run one only after an attended run of the same policy went well (`arm-manual-test`).

**You start an unattended run only when Alastair asks you to in this session and has put the controller in AUTO himself, with the cell cordoned off and the e-stop in his reach.** Otherwise prepare everything and give him the exact command to paste into his own terminal.

## Before the run

1. Run the `arm-update` skill.
2. Ask Alastair to confirm the same checks as in `arm-manual-test`, and that exactly one block is on the table, in view, with the arm clear of it. Run `uv run python -m robot_loop.cmd.look --cameras 0,1` and check it sees that one block.
3. Pick the policy file the learning owner named. Choose the suite: `learn` is 20 attempts that try small random corrections, which is what training needs; `test` is 10 attempts with none, which measures a version. Pass `--n` for a different number.

## The run

Give Alastair this command, with the policy and suite filled in:

```bash
cd ~/robot-loop
uv run --env-file .env python -m robot_loop.cmd.run_robot --policy policies/vN.json --suite learn --auto \
  --address 192.168.1.10 --calibration calibration/robot.json --cameras 0,1
```

It asks once for Enter to start, then prints one line per attempt with its outcome. It pauses and asks for a reset when no block is in view, when the controller needs attention, or after three attempts in a row cannot move. He fixes the table and presses Enter, or types `q`.

## While it runs

- To stop it after the current attempt, create the stop file: `touch ~/robot-loop/runs/robot/STOP`. You may do this yourself whenever Alastair asks or something looks wrong, because it never moves the arm. Delete the file before the next run.
- Every few minutes, count the attempts so far with `wc -l runs/robot/*.jsonl` and tell him the running total of placed attempts.

## After the run

1. Delete `runs/robot/STOP` if it exists.
2. If any upload failed, run `uv run --env-file .env python -m robot_loop.cmd.upload_bundles runs/robot/telemetry` once the internet is back.
3. About two minutes later, run `uv run --env-file .env python -m robot_loop.cmd.report --since START_TIME` and read him the robot rows.
4. Write a message for the team chat: the policy file, the suite, attempts, placed, the main failure causes, and that the batch is in the tables so the learning owner can train the next version.
