# Arm

Read `AGENTS.md`, `docs/specs/stacking.md` and `vendor/lr_mate_starter/HANDOVER_FOR_YOUR_CLAUDE.md`. Alastair's Claude follows the `arm-update`, `arm-manual-test` and `arm-loop-test` skills.

## Goal

The real arm builds towers with the same command and policy file as the sim, and every attempt is published.

## Steps

1. Fill in the controller, sheet and stack sections of https://robot-loop-plan.cooperjwhite0.workers.dev/measure, and the suction test for each block.
2. Turn off autofocus and auto exposure on the three C920s, and fix their focus.
3. Write `calibration/robot.json` from the form with `uv run --env-file .env python -m robot_loop.cmd.measurements`. It needs `"z": -330.0` under `sheet_to_world`, or the plate height the form records.
4. Run the `camera_pose` command for each camera, then check `look` against a block put on a marked spot.
5. Start with single picks of each block, attended, before the stack task lands.
6. Run one attended stack, then unattended stack and unstack runs while the learning stream trains new versions.

## Owns

`calibration/robot.json`. No agent moves the arm: Alastair starts every command that talks to `192.168.1.10`.

## Report

The step success at each level, the stack rate, the batch ids published, and anything the arm did that the code didn't expect.
