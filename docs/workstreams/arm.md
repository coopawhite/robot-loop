# Arm

Read `AGENTS.md`, `docs/specs/stacking.md` and `vendor/lr_mate_starter/HANDOVER_FOR_YOUR_CLAUDE.md`. Alastair's Claude follows the `arm-update`, `arm-manual-test` and `arm-loop-test` skills.

## Goal

The real arm builds towers with the same command and policy file as the sim, and every attempt is published.

## Steps

1. Raise the TOUCH2 height limit so the arm can reach over the tower. Two tall bricks and two short ones make a tower 230.4 mm tall, and carrying a brick over the three-high stack needs the cup at about 260 mm. First, at T1 and low override, jog the cup to 280 mm above the sheet over the stack spot, and check that the arm reaches it and that the cup and a held brick clear the cameras and the light frame. Then back up to USB, change the constant on line 9 of TOUCH2 (`IF R[13]>150,JMP LBL[90]`) to the checked height, and read the program back from the laptop as in `vendor/lr_mate_starter/event_2026-12-05/robot/TOUCH_V2.md`. Put the same height in that listing, in `calibration/robot.json` and in the team chat, so the sim matches.
2. Fill in the controller, sheet and stack sections of https://robot-loop-plan.cooperjwhite0.workers.dev/measure, and the suction test for each block.
3. Turn off autofocus and auto exposure on the three C920s, and fix their focus.
4. Copy the measured `vendor/lr_mate_starter/event_2026-12-05/calibration/robot.json` to `calibration/robot.json`, add `"z": -325.0` under `sheet_to_world` for the sheet surface, and set the height limit to the new TOUCH2 value.
5. Run the `camera_pose` command for each camera, then check `look` against a block put on a marked spot.
6. Start with single picks of each block, attended, before the stack task lands.
7. Run one attended stack, then unattended stack and unstack runs while the learning stream trains new versions.

## Owns

`calibration/robot.json`. No agent moves the arm: Alastair starts every command that talks to `192.168.1.10`.

## Report

The step success at each level, the stack rate, the batch ids published, and anything the arm did that the code didn't expect.
