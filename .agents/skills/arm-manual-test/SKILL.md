---
name: arm-manual-test
description: Use when Alastair wants to run attended or manual tests on the real FANUC arm, a baseline, air picks, or to try a new policy version one attempt at a time.
---

# Run an attended test on the real arm

In an attended run, the arm waits for Alastair's `yes` before every attempt, and he confirms or corrects the judged outcome after it. Use this to check a new policy, new code or a new calibration before any unattended run.

**You start the arm only when Alastair asks you to in this session**, with the controller in T1 and Alastair at the pendant holding the deadman and the e-stop in reach, or in AUTO once Alastair has put the controller there himself with the cell cordoned off and the e-stop in his reach; then you may run the command below and read the controller yourself. Otherwise prepare everything and give him the exact command to paste into his own terminal.

## Before the run

1. Run the `arm-update` skill, so the code is current and its tests pass.
2. Ask Alastair to confirm each of these, and wait for a yes to all:
   - The e-stop is in reach and released.
   - TOUCH is running on the controller, and the laptop's cable is in the controller (laptop 192.168.1.20, controller 192.168.1.10).
   - Both webcams are on their poles and see the whole marker sheet.
   - The table is clear apart from the block or blocks to pick.
3. Check `calibration/robot.json` exists. If not, stop and do calibration first (steps 1 to 4 of `docs/workstreams/arm.md`).
4. Pick the policy file. Use the file the learning owner named in the team chat. For a baseline, use `policies/v0.json`. Say which one you chose and why.
5. Check the cameras without touching the arm: run `uv run python -m robot_loop.cmd.look --cameras 0,1`. It must list each block on the table with a sensible position. If it sees none, check the cameras and the calibration before going on.

## The run

Give Alastair this command, with the policy file filled in:

```bash
cd ~/robot-loop
uv run --env-file .env python -m robot_loop.cmd.run_robot --policy policies/vN.json --suite test \
  --address 192.168.1.10 --calibration calibration/robot.json --cameras 0,1
```

Tell him what he will see. For each attempt, it prints the block it found, the correction and the seven moves. He types `yes` to move, `s` to skip, or `q` to stop. After the moves it prints the judged outcome. He presses Enter to accept it, or types the true outcome, then optionally a cause and a note, such as `dropped drop_in_carry fell off near the target`. The outcomes are `placed`, `not_lifted`, `dropped`, `not_seated` and `move_failed`. The causes are listed in `docs/specs/episode-log.md`.

The `test` suite is 10 attempts with no exploration. For air picks, add `--n 1` and ask him to watch that the cup stops over the block's centre.

## After the run

1. Ask him to paste the last lines it printed, including how many attempts were placed.
2. If it printed "upload failed", the laptop had no internet. Once the phone tether is back, run `uv run --env-file .env python -m robot_loop.cmd.upload_bundles runs/robot/telemetry`.
3. About two minutes later, run `uv run --env-file .env python -m robot_loop.cmd.report --since HH:MM-start-time-in-ISO` and read him the robot rows.
4. Write a short message for the team chat: the policy file, attempts, how many were placed, and anything the arm did that the code didn't expect.
