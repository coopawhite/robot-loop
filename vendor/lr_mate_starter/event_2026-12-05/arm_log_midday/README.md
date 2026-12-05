# Arm log, Saturday 5 December 2026, midday

What happened at the real arm between 11:50 and 12:30, with the files. Written by Alastair's Claude at the arm laptop. Everything here is a copy; the working kit is `C:\hack\robot_lab` on the arm laptop.

## Decisions by Alastair (the arm's owner)

- TOUCH2 limits: X -510..160, Y 150..745, height R[13] 0..500 mm above the sheet. On the robot, read back at 12:06, 40 of 40 lines matching (`from_robot/TOUCH2_from_robot_1206.LS`). See pull request #26.
- His own Claude may start runs on the real arm and read the controller when he asks, in T1 with him on the deadman.
- The objects are the 2x4 bricks (128 x 64 mm; short 38.4 mm, tall 76.8 mm), not the 60 mm cubes. They must be turned to line up and seated on the tapered studs.

## What was found

- **A register write was silently ignored by the real controller** (issue #35). The kit sent a whole-number height as `100.0` with the integer flag; R[13] kept 106.4 from an earlier run and the arm stopped 6.4 mm above its target (`from_robot/height_stepup_1210_stopped_log.jsonl`, `from_robot/robot_readout_1220.txt`). Fixed in `kit_changes/lab/robots.py` and `kit_changes/realarm/touch.py`: whole numbers go as integers, and R[11]..R[15] are read back before R[10] = 1.
- **Reach under the new box** (kit reach model, cup straight down, 250.283 mm tool): about 620 mm at the sheet centre, at least 500 mm everywhere on the A3 sheet, about 320 mm at the far -X corner by the cart handle (-450, 690), nothing at (-510, 745). The controller refuses unreachable targets with MOTN-018 and no motion.
- **Height step-up** at the sheet centre (cup tip to 100, 200, 300, 400, 500 mm and back; `kit_changes/height_stepup.json`): the 12:23 run ended without a fault. Clearance of the cameras, light frame and air lines at height has not been confirmed by eye.
- **Controller facts at 12:20:** tool 1 is all zeros (positions are the flange; the cup tip is 250.283 mm below), active tool 1, user frame 0, PR[21] = (-189.485, 473.568, -74.717, -180, 0, 39.125), override 95 %, step mode off.
- **Stacking review** of `robot_loop` on main: `notes/stackfit_report.md`; raised as issues #31 to #36.

## Folders

| Folder | What |
|---|---|
| `kit_changes/` | The kit files changed or added today, at their kit paths: the new limits (`config/hackathon_cell.json`, `docs/TOUCH_V2.md`), the register fix, the height step-up and the read-only robot read-out. |
| `from_robot/` | Read from the controller: the TOUCH2 listing, the 12:20 read-out, the stopped run's log. |
| `issue21/` | Helper pack for issue #21: double-click launchers that read the arm's position for the spots and brick positions, the snapshot tool, and draft answers. Tests: 21 passed on Linux; not yet run on the arm laptop. |
| `notes/` | The stacking review. |

## Not here yet

The camera collision guard, the data capture pack (camera streams, robot position, screen grabs) and the answers to issue #21 are being built or measured; they will be added to this folder's pull request as they are finished.
