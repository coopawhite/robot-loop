# Arm bring-up and real data

Repo `coopawhite/robot-loop`. Read `AGENTS.md`, `docs/orchestration.md`, `docs/specs/data.md`, `robot_loop/adapters/AGENTS.md` and `vendor/lr_mate_starter/HANDOVER_FOR_YOUR_CLAUDE.md` sections 4 to 7.

## Goal

The real arm runs `robot_loop/cmd/run_robot.py --auto` against `policies/v0.json` and publishes every attempt, giving the v0 baseline on the five test setups and then a steady stream of learning runs.

## Who does what

Alastair runs everything that touches the arm, at `192.168.1.10`, with the e-stop in reach. The agent never connects to the robot. It works from the pictures and logs he shares, against `fake_robot.py` on a free port, and on the laptop's code.

## Steps

1. Write `calibration/robot.json` from `calibration/robot.example.json` with Alastair: the marker sheet's offset and rotation from the arm (`touch.py locate` in his kit measures it), the real limit box from the TOUCH program, the drop targets on the plate, and colour areas if the task sorts.
2. Check the cameras see the sheet with `uv run python -m robot_loop.cmd.look --cameras 0,1`, on a frame from each C920, and tune the hue bands in its one function until each block colour is found, or swap in Alastair's vision function there.
3. Check that a positive wrist angle in `run_robot` turns the same way as R[15] on the arm.
4. Air picks: Alastair runs one attempt attended, with the hover height raised so the cup stays 50 mm above the block, and checks the cup sits over the block's centre.
5. Baseline: the five test setups with `--suite test` and v0, attended.
6. Unattended learning runs with `--suite learn --auto`, while the learning workstream trains new versions.

## Owns

`calibration/`, `robot_loop/adapters/robot/`, `robot_loop/cmd/run_robot.py`, `tests/test_robot.py`. Open a pull request for each change, mark it ready and squash-merge it.

## Report

The baseline success rate, the batch ids published, and anything the arm did that the code didn't expect.
