# Event-day pack: measured cell, brick CAD, real-arm data (Saturday 5 December 2026)

From Alastair's side, for the robot-loop team. It adds to the Thursday starter pack in the folder above: that pack was built on guesses, and this one is built on measurements from the real cell at the event. Everything here is for **simulation and analysis**. The rule still holds: **only Alastair moves the real arm.**

## What happened on the real arm

| When | Run | Result |
|---|---|---|
| 5 Dec 02:02 | Hover test over two 60 mm cubes (green, orange) | 5/5 moves |
| 02:09 | Real pick and put-back, green cube | Picked, 21/21 steps |
| 02:17 | Real pick and put-back | Picked, all steps done |
| 10:48 | At the event: cameras re-located from the A3 sheet | Both moved 3 to 9 mm relative to the sheet; robot link fine; PR[21] unchanged |
| 10:50 | Hover test | Cup centred over the cubes, so the sheet-to-robot calibration still holds |
| 10:52 | Pick with camera correction on | **Stopped by the safety limit**: the correction reached 24.3 mm (limit 20 mm) |
| 10:53 | Pick with camera correction on, orange cube | **Picked and put back**, all steps done |

The camera correction looks at tool markers 48 and 49 with the pole cameras and nudges the cup over the block before it presses. Two things came out of the 10:5x runs (details in `cell/noise_model.json` and `code/SERVO_STALE_FRAME_FIX.md`):

1. **Stale camera frames.** The Windows webcam driver keeps old frames in a queue, so every look showed the arm *before* its last move: 7.85, then 7.61 (no change after a 6.3 mm nudge), then 1.03 mm. That made the loop overshoot, and the first run hit the 20 mm limit. **Fixed and tested on the pretend robot** (a reader thread per camera, and only frames taken 0.25 s or more after arrival are used). Not yet run on the real arm.
2. **The real pick error is about 8 to 12 mm** before correction. That matches what Alastair saw by eye last night (5 to 10 mm off). Part of it is the cup sitting about 11.9 mm along flange -X from the midpoint of markers 48/49. So **simulate a camera that is roughly 8 to 12 mm off, not 6 mm**.

## Folder map

| Folder | What's in it | Start with |
|---|---|---|
| `calibration/` | **`robot.json` in robot-loop's own format** (sheet_to_world, real TOUCH2 limits, drop targets), plus the kit's raw files: `poses.json` (camera extrinsics and intrinsics), `sheet2robot.json` (7-touch fit, 1.28 mm rms), `cams.json`, `hackathon_cell.json`, `realarm_settings.json`, `cubes.json` | `robot.json` |
| `cell/` | The measured cell for sim: `cell_measured.json` (every number tagged MEASURED / INFERRED / ESTIMATE / GUESS with its source), URDF with meshes (loads in MuJoCo and PyBullet, Isaac importer), `usd/cell.usda` with cameras A and B placed and intrinsics set, `noise_model.json` with randomisation ranges, and a validation against the real camera images | `cell/README_CELL.md` |
| `cad/` | All the printed compatible blocks plus the cube, rebuilt from the original Fusion scripts: STEP, STL, OBJ, convex collision pieces, URDF and USD per part, `parts.json` with studs, sockets, pick faces, mass, centre of mass, inertia and colours | `cad/README_CAD.md` |
| `real_data/` | Every real run as flat tables: `real_runs.csv`, `real_moves.csv` (39 moves with times and distances), `servo_looks.csv`, `cube_finds.csv`, the find JSONs, `servo_corrections.jsonl`, and `real_runs_raw_logs.zip` (the full log.jsonl, MCAP, plan and run sheet per run) | `summary.json` |
| `camera_views/` | Today's pole camera images: the sheet locate (raw and annotated) and the cube find (raw and annotated) | |
| `robot/` | `TOUCH2_from_robot.LS` (the TP program as read back from the controller), `TOUCH_V2.md` (the register contract), the tool marker print PDF | `TOUCH_V2.md` |
| `code/` | `robot_lab_code_2026-12-05.tar.xz`: Alastair's whole kit, source only (realcam, realarm, lab, tests, docs, scripts, about 1,700 files, with the servo fix included). Plus the fix notes and test output | below |
| `docs_last_night/` | Last night's handover and the kit docs (SIM_TO_REAL, SATURDAY_RUNBOOK, HACKATHON_CUBES, ANTIOCH_LRMATE, and others) | `00_READ_ME_FIRST_Cooper.md` |

Unpack the code: `tar -xf code/robot_lab_code_2026-12-05.tar.xz -C some_folder`. This works on Windows 10 and 11, macOS and Linux. Tests: `PYTHONPATH=. python tests/test_servo.py` (also test_realarm, test_realcam, test_practice, test_hackathon; all pass).

## The numbers you'll want first

| Thing | Value | Status |
|---|---|---|
| Robot | LR Mate 200iC/5L, R-30iA, controller 192.168.1.10 | |
| World frame | FANUC WORLD, mm, Z up | |
| Sheet surface | Z = -325 mm (plate top -330, board 5 mm) | Measured |
| Sheet in world | `robot.json`: sheet_to_world x 20.98, y 588.15, rotation 179.938° (robot-loop convention: origin bottom-left, x right, y up). The marker 0 centre lands at world (-26.8, 342.2) | Measured, 7 touches |
| Tool | Controller tool 1 is the **flange**. The cup tip is 250.283 mm below it | Measured. The older Antioch build and `hackathon_cell.json` say 245; use 250.3 |
| PR[21] | Flange (-189.485, 473.568, -74.717, W -180, P 0, R 39.125), cup tip on the sheet | Read from the robot |
| Reach box (TOUCH2) | X -510 to 160, Y 150 to 745, height 0 to 500 mm above PR[21], wrist ±90° | On the controller, read back 12:06 5 Dec; it refuses anything outside. Coarse: by the reach model about 620 mm is reachable at the sheet centre and at least 500 mm across the A3 sheet, but only about 320 mm at X -450, Y 690 near the cart handle, and an unreachable target gives MOTN-018 and no motion. The 300 mm hover clearance to the cameras and light frame is not checked yet |
| Camera A | World (44.7, 726.4, 458.0) mm, about 783 mm above the sheet, 61° down | Measured 10:48, 1.12 px reprojection |
| Camera B | World (-421.0, 720.1, 472.6) mm, about 798 mm above the sheet, 61° down | Measured 10:48, 1.03 px |
| Intrinsics | 1920x1080, fx about 1400 px (horizontal FOV about 69°) | **Estimate**; no checkerboard yet |
| Move timing (T1, real) | About 1.07 s per move plus 0.027 s per mm (about 38 mm/s effective) | Fitted from 39 real moves |
| Suction | RO[3] suck, RO[2] blow; 0.1 s laptop wait plus 0.3 s in TOUCH2 | |
| Cup | 42 mm lip | |

## The blocks

The team is using the **compatible brick family**: 32 mm stud pitch (4x toy-brick scale), 38.4 mm per course. Studs are only at the ends, so the 42 mm cup always has a flat middle to land on.

| Part | Size (mm) | Estimated mass |
|---|---|---|
| D1 brick 2x3 | 96 x 64 x 38.4 | 61 g |
| D2 brick 2x4 | 128 x 64 x 38.4 | 79 g |
| D3 round arch 2x6 | 192 x 64 x 76.8 | 136 g |
| D4 cap 2x2 | 64 x 64 x 38.4, smooth top | 41 g |
| D5 baseplate 6x4 | 192 x 128 x 9.6, not picked | 104 g |
| D7 tall brick 2x4 | 128 x 64 x 76.8 | 137 g |
| E1, E2, E3 robot figure | legs, body (156 wide with arms), head | 75 to 85 g each |
| A cube | 60 | 52 g |

- **Masses:** estimated from Alastair's print settings (1.2 mm walls with a 0.4 mm nozzle, 10% infill, PLA). Allow ±15% until the parts are weighed.
- **Colours on the table today:** tan and white bricks; green and orange cubes. HSV readings are in `cad/parts.json`.
- **Volumes:** within 0.15% of the Fusion originals.
- **Stacking:** a stacked 2x4 seats with a 0.26 to 0.29 mm gap. In the sim, use a contact offset of about 0.2 mm, or the parts will jam.

## Things in robot-loop to check against this

- `robot_loop/adapters/robot/vision.py`:
  - **HUES "orange" (7 to 24) will also catch the tan bricks.** Tan reads H 17 to 18, S 134 to 158 on camera A.
  - **White bricks on the white sheet can't be found by colour.**
  - **KINDS has no tall brick, arch or robot parts.** A D7 lying on its side looks like a 2x4 from above, but it is 64 mm tall.
- `vision.py` uses a flat homography, so a block's top face (38 to 77 mm up) is measured as if it lay on the sheet. From about 61° down, that puts the centre off by about the block height times 0.55: roughly 20 to 40 mm, along the camera's view direction. `cell/` has the full 3D camera models to correct this.
- The sim cameras in the older starter pack were on the wrong sides of the cell. Use `cell/usd/cell.usda` or `cell_measured.json`.

## Still to measure (would make the sim more honest)

- A checkerboard calibration for the C920 intrinsics.
- A 4-point TCP for the cup.
- The marker bar's offset from the cup axis.
- Camera latency on the real PC.
- A re-touch of the sheet (worst residual 2.2 mm).
- The wrist camera's pose.
- The real part masses and cup seal on printed tops.
