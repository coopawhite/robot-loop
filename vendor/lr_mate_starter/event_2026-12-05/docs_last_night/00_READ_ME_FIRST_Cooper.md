# Handover for Cooper: real LR Mate cell, Saturday 5 December 2026 (morning of the hackathon)

From Alastair (written with Claude). Everything here was measured on the real robot and cameras between 10 pm Friday and 2:30 am Saturday, unless it says "sim" or "not tested".

## 1. Where we are

- **The real arm has picked cubes found by the cameras.** Two 60 mm cubes (green, orange) were found by two pole cameras, then picked by suction, lifted 60 mm and put back. The robot did it on its own through our TOUCH2 program. Every move was read back from the controller and was 0.0 mm off the commanded target.
- **Accuracy problem:** the cup arrives 5–10 mm off the cube in X/Y. The two cameras agree with each other to 0.4–1.0 mm, so the error is in the camera-to-robot link (touch calibration, estimated lens intrinsics, tool offset), not in seeing the cubes.
- **Today's main goal:** fix that error with the cameras, in a closed loop. Measure the cup (tool markers 48/49 on the bar, now fitted) and the cube in the same camera frame, move by the difference, and repeat until under 1.5 mm. Calibration errors cancel that way.
- **Then:** a self-improving practice loop (pick a cube, put it somewhere new, look, learn). It runs in T1 while Alastair holds the deadman, then in AUTO in the safe area. All of it is logged in your bundle format for analysis.
- **Speed:** the pick run took 94 s for two cubes. It was slow on purpose: 10 % override, and Enter pressed before each move. Software speed-ups are in but not yet run on the robot.

## 2. The cell

- FANUC LR Mate 200iC/5L, R-30iA Mate controller, on a cart. Suction cup on a spring plunger under an aluminium bar on the flange. The cup is on the wrist axis, 42 mm lip. Schmalz ejector: **suction RO[3], blow-off RO[2]**.
- Work surface: an engraved **A3 ArUco sheet**, 5 mm thick (DICT_4X4_50, ids 0–23, 25 mm markers on a 65 mm grid; centre of marker k = (47.5 + 65·(k%6), 51 + 65·(k//6)) mm). It sits **beside** the robot, not in front.
  - In robot base coordinates the sheet covers about **X −400 to +20, Y 290 to 590**. Sheet centre is about (−189, 440).
  - The sheet's top row (ids 0–5) is nearest the robot. Sheet x runs along robot −X.
- Cubes: **60 mm, green and orange** (`calibration/cubes.json`). White cubes can't be seen on the white sheet. Yellow sits at about hue 25, the top of our orange range.
- Tool markers **48 and 49** (22.5 mm squares on 30 mm plates, same ArUco dictionary) are now on the bar either side of the cup, facing up. 49 is on the ejector end. Printable file in `tool_markers/`.

## 3. How a computer drives the robot (the port your robot-loop talks to)

The PC (192.168.1.20) writes numeric registers on the controller (192.168.1.10) over its built-in web server. The TOUCH2 program on the controller does the moving. Full listing: `robot/TOUCH2_readback_from_robot.LS`, read back from the robot, 40 lines, verified line by line.

| Register | Meaning |
|---|---|
| R[11], R[12] | target X, Y in mm, robot base frame (user frame 0) |
| R[13] | height in mm **above PR[21]** (0–150) |
| R[14] | cup: 0 = off, 1 = grip (suction on, 0.3 s wait), 2 = let go (suction off, 0.3 s blow-off puff) |
| R[15] | wrist angle in degrees, added to PR[21]'s R (±90) |
| R[10] | handshake: the PC writes 1 = go; TOUCH2 writes 2 = arrived, or 9 = refused (outside limits) |

- **Limits typed in TOUCH2:** R[11] −505..105, R[12] 185..695, R[13] 0..150, R[14] 0..2, R[15] ±90. Anything else gives R[10] = 9 and no motion.
- Motion is `L PR[20] 100mm/sec FINE`: straight line, stops exactly at each target. Speed is also scaled by the pendant override.
- **PR[21]** = (−189.485, 473.568, −74.717, W −180, P 0, R 39.125), tool 1, frame 0, cup tip touching the sheet centre. So **R[13] = height of the cup tip above the sheet surface.**
- **Tool 1 is the flange, not the cup tip.** Positions read from the robot (PR[21], current position) are 250.283 mm higher than the cup tip. Our kit plans cup-tip Z in a frame where the sheet surface is −325, so robot Z = kit Z + 250.283. Only the real-robot link applies this (`real_z_offset_mm` in `calibration/hackathon_cell.json`). R[13] is the same in both frames.
- With these limits, the config's work area (the "legacy_photo" layout: x −500..100, y 190..690) is inside TOUCH's box. So `teamloop/touch.py` TouchFrame is now the identity: your port's x/y are the robot's.
- Reading (no motion): `/MD/NUMREG.VA` (registers), `/MD/POSREG.VA` (PR[21]), `/KCL/show curpos` (current position), `/MD/TOUCH2.LS` (the program). PowerShell's Invoke-WebRequest rejects the controller's HTTP headers; Python's http.client and urllib are fine.
- One move costs about 1–1.5 s of web-link overhead on top of travel time: register writes, polling R[10], reading the position back. Speed-ups in the kit (not yet on the robot): only changed registers are rewritten, polling every 40 ms, and suction is switched together with the contact move.

## 4. Cameras and calibration (files in `calibration/`)

- **Three Logitech C920s at 1920×1080, MJPG.**
  - `cams.json`: **A = index 1, B = index 2** (pole cameras), **wrist = index 0** (mounted upside down, `"rotate": 180`).
  - Windows renumbers cameras when they're replugged, so check before trusting the file.
- **Pole camera poses** (`poses.json`, solved from the sheet markers at 00:34). Intrinsics are still the C920 estimate (fx = fy = 1400, no distortion).

| Camera | Markers | Reprojection | Position (robot base frame, mm) | Height above sheet | Looks down | Aims at |
|---|---|---|---|---|---|---|
| A | 24/24 | 1.15 px | X 53, Y 726 | 784 | 61° | robot (−89, 313) |
| B | 24/24 | 1.12 px | X −423, Y 725 | 796 | 61° | robot (−225, 321) |

  Both pole cameras stand on the far side of the sheet from the robot, about 1 m apart, looking back towards the robot base. **Use these numbers to place the cameras in Antioch/MuJoCo** so simulated pictures look like ours. In the robot's world frame the sheet surface is about Z −325 (the plate is at −330), so the cameras are at about Z +460.
- The cameras re-solve their pose from the sheet markers on every look, so a bumped pole doesn't matter as long as 8 or more markers are visible.
- **Sheet → robot** (`sheet2robot.json`): 7 cup touches on marker centres, **rms 1.28 mm**, max 2.2 mm, scale 0.996. Rotation is about 180°, with sheet Y mirrored against robot Y (check the sign when you write an adapter). Offset (20.7, 291.2). Sheet surface Z −74.3 in the robot's flange frame.
- **Cube finding:** colour masks plus fitting a cube of known size in both cameras.
  - With 60 mm cubes the two cameras agree to 0.4–1.0 mm, confidence about 0.9.
  - The search is limited to the sheet plus 40 mm: a blue compressor beside the cart was being found as cubes.
  - Before and after pictures are in `camera_views/` (`find_*_0154` = before the colour fix; `find_*_0200` = after).

## 5. Real run data (in `runs/`)

- `REAL_pick_0209_log.jsonl`: the full event log of the first real pick run (02:09–02:10), 12 moves.
- `REAL_pick_0209_moves.csv`: one row per move, with time, travel time, target, readback error and the R[11]–R[15] actually written. Total 93.9 s; worst readback error 0.0 mm. That run is Enter-per-move at 10 % override, so the timing is dominated by people and override.
- `find_0200_two_cubes.json`: the camera result the pick used. Per cube: robot X/Y, top height, size, yaw, confidence, camera disagreement.
- `pick_plan_example.json`: the plan format the arm runs. A list of `pick` / `place` steps with cup-tip xyz in mm.
- Hover test (02:03): the cup hovered over each cube. By eye it was 5–10 mm off in X/Y and about 10 mm high. We now press 15 mm below the cube top the cameras give; the plunger takes up to 35 mm.

## 6. What's built and what isn't (as of 06:30)

**On the robot PC (Dell, `C:\hack\robot_lab`):**
- Cameras, calibration, cube finder, TOUCH2 link.
- `RUN_PICKS_T1.bat`: find → plan → dry run on a pretend controller → real run. In T1, starting the file is Alastair's approval; the arm then moves only while he holds the deadman.
- Hover and pick test files, footage recording and processing, and overnight sim training (`START_TRAINING.bat`; it was started on the old layout and needs restarting).
- The full kit: `robot_lab_2026-12-05_0230.zip`, 129 MB, sent separately.

**camservo (built 02:30–03:05 in a separate chat; simulation only, not yet wired to the robot or real pictures):**
- `camservo_2026-12-05.zip`, 2.6 MB, on Alastair's other PC.
- Tool-marker cup measurement: two-camera triangulation, or one camera plus the known marker height. Sim error 0.1–0.4 mm.
- An occlusion-aware cube fit: 0.2 mm mean when the arm partly hides a cube, against 23 mm for the old blob centre.
- The closed-loop servo: 1.5 mm tolerance, at most 3 moves, at most 15 mm a step and 20 mm in total.
- A wrist-camera model taught by the pole cameras.
- A capped self-refining calibration: from 6 mm to about 0.45 mm in 20 simulated attempts.
- A practice-session chooser and scorer, and a hook for our runner.
- Still needed: Alastair measures `marker_above_cup_mm` with a ruler (marker face height above the sheet with the cup on the sheet), then it gets wired in today.

**Data for you:** practice attempts will be written with `teamloop/bundle.py` `BundleWriter`, one bundle per attempt.
- Files: `attempt.json` (episodes row), `frames.jsonl` (one row per move, LeRobot column shape), before/after PNGs, `review.json` on failures, `manifest.json` written last.
- Plus our extras: hover-look images, every servo correction (commanded X/Y, measured cup, target, correction, cameras used), readbacks.
- Field names come from the `FIELDS` / `FRAME_FIELDS` tables at the top of `bundle.py`. Change only the right-hand side if your schema differs.
- Failure causes are one of: vision_miss, cup_offset, seal_fail, drop_in_carry, place_offset, move_rejected, out_of_reach, operator_stop, unknown.
- Real attempts carry weight 5, sim 1, as in your plan.

## 7. Where you can help most today

1. **Analysis of the practice data as it arrives:**
   - first-approach error (`first_err_mm`) against position on the sheet, and whether it shrinks as the calibration refines;
   - servo moves per pick;
   - failure causes;
   - time per pick.
   Note: where the cube *lands* is not a measure of aim, because pick and place errors cancel. Use the servo log.
2. **Sim/Antioch to match the real cell:** legacy_photo layout (work area beside the base), the camera poses above, 60 mm green/orange cubes, a 5 mm sheet, TOUCH2's limits and cup codes. Real camera intrinsics are about fx 1400 at 1920×1080.
3. **Bundle schema check:** does `bundle.py`'s naming match your Iceberg tables and R2 layout (`raw/<attempt_id>/<written_at>/`)? Tell us any renames.
4. **Your robot-loop adapter:**
   - `move(x, y, height, cup, angle)` maps straight onto R[11], R[12], R[13], R[14], R[15] plus the R[10] handshake.
   - `look()` is `realcam.eyes.RealEyes().look()`: robot x/y, top height above PR[21], yaw.
   - The checked wrapper is `teamloop/checked.py` `CheckedArm` (limits re-read from config). Any real motion still goes through our gates and Alastair's deadman.
5. **VLA:** SmolVLA/ACT training scripts are in the kit (`docs/VLA.md`). The RTX 3070 PCs can fine-tune overnight. Real footage will come from the practice runs.

## 8. Safety rules we run by (please keep to them)

- Real motion only when Alastair starts the run himself. In T1 he holds the deadman. In AUTO: a typed checklist, a real barrier or interlock (never a jumper on the fence circuit), e-stop tested, and the organisers' OK.
- Every plan is validated (reach, wrist, collisions, TOUCH limits) and dry-run on a pretend controller first. Every move is read back from the robot; more than 2 mm off stops the run.
- Learned policies run in shadow mode unless deliberately allowed. A language model never sends free-form motion.
- A full controller backup goes to USB before any pendant change.

## 9. What's in this pack

| Folder | Contents |
|---|---|
| `calibration/` | `cams.json`, `poses.json`, `sheet2robot.json`, `cubes.json`, `hackathon_cell.json` (cell config: layout, TOUCH limits, PR[21], flange offset), `realarm_settings.json` |
| `robot/` | `TOUCH2_readback_from_robot.LS` (the program as on the controller), `TOUCH_V2.md` (listing, cup codes, how it was entered) |
| `camera_views/` | numbered-marker views from A and B, raw pole pictures with two cubes, the wrist view, and find results before and after the colour fix |
| `runs/` | real pick run log + per-move CSV, the find result, an example plan |
| `docs/` | TEAMLOOP (bundle format), VLA, SATURDAY_RUNBOOK, REALCAM_TONIGHT, HACKATHON_CUBES, TEAM_QUICKSTART, SIM_TO_REAL, DATA_SCALING, ANTIOCH_LRMATE, ANTIOCH_DATAGEN, MOCK_CHALLENGE, REAL_ROBOT |
| `tool_markers/` | the printable 48/49 marker sheet |

Sent separately: `robot_lab_2026-12-05_0230.zip` (the whole kit, 129 MB). Ask Alastair for `camservo_2026-12-05.zip` (2.6 MB) if you want the correction code before it's merged.
