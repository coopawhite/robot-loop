# Arm

Read `AGENTS.md`, `docs/specs/stacking.md` and `vendor/lr_mate_starter/HANDOVER_FOR_YOUR_CLAUDE.md`. Alastair's Claude follows the `arm-update`, `arm-manual-test` and `arm-loop-test` skills.

## Goal

The real arm builds towers with the same command and policy file as the sim, and every attempt is published.

## Steps

1. Check the hover clearance. TOUCH2 on the controller limits X to -510..160 and Y to 150..745 (lines 4-7), the height R[13] to 0..500 mm above the sheet (line 9, `IF R[13]>500,JMP LBL[90]`) and the wrist angle to -90..90; it was read back from the controller at 12:06 on 5 December, 40 of 40 lines matching the listing in `vendor/lr_mate_starter/event_2026-12-05/robot/TOUCH_V2.md`. The box is coarse. By the reach model the arm reaches about 620 mm above the sheet at its centre and at least 500 mm everywhere on the A3 sheet, but only about 320 mm at the far -X corner near the cart handle (X -450, Y 690). The controller refuses an unreachable target with MOTN-018 and no motion. Whether a 300 mm hover clears the cameras and the light frame has not been checked yet. Two tall bricks and two short ones make a tower 230.4 mm tall, and carrying a brick over the three-high stack needs the cup at about 260 mm. At T1 and low override, jog the cup to 300 mm above the sheet over the stack spot and check that the cup and a held brick clear the cameras and the light frame. If they don't, lower line 9 to a height that clears, read the program back, and put the same height in that listing and in `calibration/robot.json`.
2. Fill in the controller, sheet and stack sections of https://robot-loop-plan.cooperjwhite0.workers.dev/measure, and the suction test for each block.
3. Turn off autofocus and auto exposure on the three C920s, and fix their focus.
4. Copy the measured `vendor/lr_mate_starter/event_2026-12-05/calibration/robot.json` to `calibration/robot.json`, add `"z": -325.0` under `sheet_to_world` for the sheet surface, and set the laptop's limits: x -505..125, y 185..695 (narrower than TOUCH2's, to keep the cup away from the camera poles at y 720 and over, #40, while still covering the park pose at x 120), height 0..500.
5. Run the `camera_pose` command for each camera, then check `look` against a block put on a marked spot.
6. Start with single picks of each block, attended, before the stack task lands.
7. Run one attended stack, then unattended stack and unstack runs while the learning stream trains new versions.

## Owns

`calibration/robot.json`. Only Alastair's own Claude at the arm laptop may start a run on the arm or read the controller at `192.168.1.10`, when Alastair asks it to in that session, in T1 with him at the pendant holding the deadman and the e-stop in reach, or in AUTO once Alastair has put the controller there himself with the cell cordoned off and the e-stop in his reach. No other agent moves the arm.

## Report

The step success at each level, the stack rate, the batch ids published, and anything the arm did that the code didn't expect.
