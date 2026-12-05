# Tool marker calibration: putting the CUP (not the marker midpoint) on the target

5 December 2026

## What was wrong

The camera "servo" finds the cup from the two ArUco markers on the gripper bar (48 and 49). It assumed the cup
sits exactly under the **midpoint** of the two markers. The real logs from this morning show it doesn't: the cup
is about 8 to 12 mm away from the midpoint, always on the same side of the bar. So the servo carefully put the
midpoint on the cube and left the cup 8 to 12 mm off.

Because the bar turns with the wrist, the offset is stored relative to the bar itself, not as a fixed direction
on the sheet:

- **a** = mm along the bar, from 48 towards 49
- **b** = mm across the bar (90 degrees clockwise from "48 towards 49", looking down on the sheet with the
  arrow edge at the top)
- cup = midpoint + a along + b across

The calibration also measures how high each marker sits above the cup tip (it was never measured, so the
one-camera fallback had nothing to work with).

Nothing here writes to the robot or moves it. You jog on the pendant; the laptop only **reads** the robot's
position (the same read-only web page as before) and looks through cameras A and B.

## Before you start

- Cameras A and B located (`realcam locate` done today) and `realcam\sheet2robot.json` present (it is).
- Pendant in **T1**, deadman held, jog speed low (10 % or less is plenty).
- Tool 1 active, user frame 0, the cup pointing straight down (W -180, P 0), as for PR[21].
- Suction off. Watch the vacuum hose when you turn the wrist.

## Step 1 - can the cameras see the markers? (`scripts\MARKER_CHECK.bat`)

1. Jog the cup roughly over the middle of the sheet, 50 to 100 mm up.
2. Double-click `scripts\MARKER_CHECK.bat`. It prints, for each camera, which of 48 / 49 it sees and how big
   each looks in pixels. Press Enter to look again, `q` to quit.
3. What you want to see:
   - **GOOD: both cameras see both markers** - best. Each marker is triangulated from two cameras.
   - **OK: each marker is seen, but not by both cameras** - works, but about 2 mm less accurate. This is what
     happened this morning (each marker only seen by one camera).
   - **NOT ENOUGH** - turn the wrist a bit, or nudge a pole camera, until each marker is seen.
   - Marker size: 25 px or more is fine; 40 px or more is better.
4. Turn J6 through the range you'll use (about R -50 to +129) and check the markers stay visible. Note any
   angle where one drops out.

The pictures (with the markers outlined) are saved in `runs\realcam\toolcal_<time>\visible_A.jpg` and `_B.jpg`.

## Step 2 - calibrate (`scripts\TOOL_CALIBRATE.bat`)

It is guided. For each sample you jog, let go of the keys, then press Enter on the laptop. Three samples is the
minimum; four or five is better.

1. Double-click `scripts\TOOL_CALIBRATE.bat`. It prints the point to work around: by default the sheet point
   under PR[21] (robot X -189.5, Y 473.6, the sheet centre). To use a sheet marker instead, run it from a
   command prompt as `scripts\TOOL_CALIBRATE.bat --marker 14`.
2. **Sample 1:** on the pendant, jog (WORLD) until the cup is over the point, about **60 mm above the sheet**
   (robot Z about -15 on the pendant; the cup touches the sheet at Z -74.7). Don't MOVE_TO PR[21] itself:
   that puts the cup on the sheet. Jog **J6** (JOINT jog) to about **R -20** (that is PR[21]'s R 39 minus
   60 degrees). Let go of the keys. Press **Enter**.
3. **Sample 2:** jog J6 back to about **R 39** (PR[21]'s angle). You can also change the height a little
   (40 to 100 mm up). Let go. Press **Enter**.
4. **Sample 3:** jog J6 to about **R 100**. Let go. Press **Enter**.
5. Optional samples 4 and 5: move 30 to 50 mm sideways in X or Y (WORLD jog), any wrist angle, Enter each time.
6. Type **d** and Enter when done. It prints the result and asks **Save this to realcam/tool.json? y/n**.
   Type **y** if the numbers look good (below). The old `tool.json` is backed up first
   (`realcam\tool.json.bak_<time>`).

Other keys at the prompt: **u** = throw away the last sample, **q** = quit without saving.

Touching the sheet is allowed but not needed: hovering is just as good, because the "true" cup position comes
from the robot's own position (through the sheet map). Only J6 and X/Y/Z jogs: don't change W or P (a sample
with the tool tilted more than 1 degree is refused, and one where the arm moved while the pictures were taken is
refused too).

### What the numbers mean

After each sample it prints `offset this sample: a ... b ...` and the running mean. At the end:

| Line | Good | Worry if |
|---|---|---|
| cup offset from the 48/49 midpoint, \|offset\| | about 8 to 13 mm (this morning's logs) | over 20 mm, or near 0 |
| spread between samples | under 1 mm | over 1.5 mm (a marker loose or bent, or a camera knocked) |
| check error on these samples, worst | under 1.5 mm | over 2 mm |
| wrist angles span | 100 degrees or more | under 30 degrees (turn J6 further) |
| marker 48 / 49 above the cup tip | about 190 to 200 mm, "triangulated" | "single-marker pose" (only one camera saw it) |
| fit with a constant camera/map bias | bias under 1.5 mm | over 1.5 mm: the cameras or the sheet map are off, not the tool. Re-run locate, or re-touch the sheet |

Any WARNING lines say what to do. If unsure, don't save; send the log (`runs\tool_calibrate.txt`) to Claude.

## Step 3 - acceptance test (`scripts\TOOL_CHECK.bat`)

1. Double-click `scripts\TOOL_CHECK.bat`.
2. Jog anywhere over the sheet (cup 40 to 100 mm up), any wrist angle, let go, press Enter. It prints:
   `cameras say the cup is X mm from where the robot says -> GOOD / NOT GOOD`, plus what the old midpoint
   method would have said.
3. Do 4 or 5 checks: different spots on the sheet, and wrist angles near both ends of the range. `q` to quit.

**Pass: under 2 mm at every check** (under 1 mm is excellent). The old midpoint answer should show about 8 to
12 mm, which is the error you've just removed. If a check is over 2 mm only at one end of the sheet, re-run
`realcam locate`; if it's over 2 mm only at certain wrist angles, redo Step 2 with more samples at those angles.

After that, the servo (HOVER_TEST.bat, PICK_TEST.bat, practice) uses the calibration automatically: its logs
now say `both markers + cup offset`.

## Logs and files to send Claude

- `runs\marker_check.txt`, `runs\tool_calibrate.txt`, `runs\tool_check.txt`
- `runs\realcam\toolcal_<time>\` - the samples (`samples.jsonl`), the result (`result.json`), checks
  (`checks.jsonl`) and pictures. Claude can re-solve saved samples without the robot:
  `python -m realcam.toolcal --resolve runs\realcam\toolcal_<time>\samples.jsonl`
- `realcam\tool.json` (the result) and its backup.

## What changed in the code

New and changed files (copies in `files/`, same folders as in `robot_lab`):

- `realcam/toolcal.py` (NEW): `python -m realcam.toolcal` with `--visible`, guided calibration (default),
  `--check`, `--resolve`. Read-only robot access through `realcam.robotlink.RobotReader` (curpos and PR[21]
  only); fresh pictures through `realcam.cameras.FreshCams`. Cup tip height = curpos Z - 250.283 - (-325).
  True cup sheet XY = `sheet2robot.to_sheet(curpos X, Y)` (or the named point with `--truth point`).
- `realcam/servo.py` (CHANGED): tool.json `cup_offset` `{"v": [a, b], "n", "rms_mm", ...}` is used when both
  markers are seen (`cup = midpoint + a ex + b ey`, ex = unit 48->49 in sheet XY, ey = ex turned +90 degrees).
  Per-marker one-marker offsets (`axis_offset`) are now learned to that calibrated cup and tagged `"to": "cup"`;
  old entries learned to the midpoint are ignored once a cup offset exists and are re-learned. Per-marker
  heights `marker_above_cup_each` are used for the one-camera method. New helpers `marker_points_from_dets`,
  `pair_frame`, `cup_offset`, `cup_xy_both`, `learn_axis_offset`, `marker_above`. Servo logs add
  `midpoint_sheet_xy`. With no `cup_offset` in tool.json everything behaves exactly as before.
- `realcam/synth.py` (CHANGED): `tool_markers(..., offset=(a, b), dz=...)` for synthetic bars whose midpoint is
  not over the cup, and a tilted bar. Defaults unchanged.
- `scripts/MARKER_CHECK.bat`, `scripts/TOOL_CALIBRATE.bat`, `scripts/TOOL_CHECK.bat` (NEW): CRLF, ASCII, log to
  `runs\*.txt`, pause at the end, never start a real run.
- `tests/test_toolcal.py` (NEW, 13 tests): offset recovered within 0.5 mm from 3 wrist angles, marker heights,
  backup and save, `--check` (about 12 mm before, under 0.5 mm after), the servo converging the cup (not the
  midpoint) onto the target, one-marker fallback, `--visible`, `--resolve`, refused samples, one-camera mode,
  the .bat files.

Tests run: `tests/test_toolcal.py`, `test_servo.py`, `test_realarm.py`, `test_realcam.py`,
`test_practice.py`: all pass.
