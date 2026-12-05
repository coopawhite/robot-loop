# Real cameras tonight: find the cubes, then air picks, then first picks

`realcam/` reads the cameras and, read-only, the robot's position. It never writes a register and never moves
the arm. All motion goes through `realarm` under its own checks: typed `run on robot`, T1 and the deadman.
You jog the arm yourself.

The synthetic check (no hardware) puts the cubes within **0.5 mm** in sheet mm and within **0.9 mm** in robot
mm. Yaw is within 0.3 deg. It also picks the right cube set (25/40/55 mm or 60/75/90 mm) from the size alone.
The check still passes when the focal-length estimate is 4 % out. Real error will be larger. Aim for under
3 mm, and measure it at step 8.

## 0. Before you start (5 min)

```
scripts\realcam_setup.bat        (once; optional) swaps opencv-python-headless for opencv-python so windows open
python -m realcam selftest       must print "PASS (< 3 mm)"
```
You can skip the swap. Then use `view --snap` and the saved JPGs instead of live windows. Everything else works.

## 1. Mount and light

- **Pole cameras A and B** go at the cart's two far corners, about **0.9 m above the table**, pointing
  **65–70 deg down** at the sheet. Each camera must see **at least 10 sheet markers (aim for 12+)** and the
  whole area where the cubes go. Lock the poles with tape or clamps. **If a camera gets knocked, re-run step 5.**
- **Wrist camera**: rigid on the tool and looking down past the cup. You only need it for the optional step 10.
- **Sheet**: flat and taped down at all four corners. The arrow edge holds ids 0..5. The sheet has to sit inside
  the TOUCH box (X 250..850, Y -450..450). **If the sheet moves, redo step 6.** (Cameras only: step 5.)
- **Light**: even room light with no direct sun and no glare on the sheet. Keep other red, green or blue objects
  at least 25 cm away from the sheet. Turn the room lights on before step 5 and keep them the same all night.
- **USB**: three C920s at 1080p MJPG. If one won't open, put each camera on its own port or controller.

## 2. Assign the cameras

```
python -m realcam list           (or scripts\realcam_list.bat)
```
It prints every index that opens, with its resolution and how many sheet markers it sees. It also saves one JPG
per index in `runs\realcam\list_*`. Open those to see which index is which camera, then type the index for A,
B and the wrist. The result goes to `realcam\cams.json`. Without prompts: `--assign A=1,B=2,wrist=0`.
**Unplugging can renumber the cameras, so run `list` again after any replug.**

## 3. Look

```
python -m realcam view           (s = save frames, f = cube finding on/off, q = quit)
python -m realcam view --snap    (no window: one JPG per camera in runs\realcam)
```
Check that each pole camera shows **10+ markers** (yellow outlines with ids) and that the markers are sharp.
Focus is locked at 0 (infinity). If the markers look soft, set `"focus": 10` (or 20) for that camera in
`realcam\cams.json` and look again. Exposure and white balance stay on auto. To lock them, set `"exposure": -6`
or `"wb": 4000` in `cams.json`.

## 4. Intrinsics (optional)

The default is a C920 1080p **ESTIMATE**: fx = fy = 1400 px, centre principal point, no distortion. It is
good enough to start with, because the synthetic check passes even with the focal length 4 % out.
```
python -m realcam calib-intrinsics --cam A --sheet   (refines only the focal length from the sheet as A sees it now)
python -m realcam calib-intrinsics --cam A --chess 9x6 --square 25 --live 15   (full calibration: move a printed chessboard)
```
If the refined fx falls outside about 1300..1500 px, delete `realcam\intrinsics.json` and keep the estimate.

## 5. Locate the pole cameras

```
python -m realcam locate         (or scripts\realcam_locate.bat)
```
What good output looks like for each camera: **10–24 markers**, reprojection **under 1 px (about 0.5 mm)**,
camera **850–950 mm above the sheet**, looking **60–72 deg down**. The result is saved to `realcam\poses.json`,
and the images go to `runs\realcam\locate_*`.
If it fails or reprojection is above 1.5 px: you have too few markers (re-aim), the sheet isn't flat, the
markers are blurred (focus) or there is glare.

## 6. Sheet -> robot (you jog; it only reads)

```
python -m realcam sheet2robot    (or scripts\realcam_sheet2robot.bat)
```
It reads PR[21] once, read-only. Then it prompts for markers **0, 5, 23, 18**, in that order. For each one:
in **T1 with the deadman**, jog the cup tip down until it **just kisses the paper at the marker centre**, then
press Enter. The tool reads `/KCL/show curpos`. If the link is down, type `X Y Z` from the pendant. Type `skip`
to leave a marker out.
What good output looks like: residuals **under 1–2 mm** (it warns above 2 mm), scale **1.000 ± 0.005** (if not,
the sheet wasn't printed at 100 %), and a Z spread of a few mm at most.
It also prints where the sheet centre and markers 0 and 23 are in robot X Y. Check that against the pendant.
It saves `realcam\sheet2robot.json`, including PR[21].
Fallback without touching (rough, 5–20 mm): put PR[21]'s XY over marker 14 by eye, then:
`python -m realcam sheet2robot --fallback --under-id 14 --sheet-x-dir +Y --plate-z <Z>`. Here
`--sheet-x-dir` is the robot direction that the sheet's ids 0 -> 5 run along.

## 7. Colours (only if a cube isn't found)

```
python -m realcam tune --cam A                  (sliders; 1 red, 2 green, 3 blue, s save, q quit)
python -m realcam tune --image runs\realcam\...\A_raw.jpg --sample X,Y,12 --colour red   (no window: sample a pixel square)
```
The result is saved to `realcam\colours.json`. Red needs two hue ranges, and the sliders handle that (Hmax is
the end of the low range, Hmin the start of the high range).

## 8. Find the cubes

```
python -m realcam find [--set original|large]    (or scripts\realcam_find.bat)
```
For each cube it prints: colour, size and set, sheet mm, **ROBOT X Y**, top Z, **height above PR[21]**, angle,
confidence, how many cameras saw it, and how far apart the two cameras' answers were. Everything is saved to
`runs\realcam\find_*\` (find.json plus raw and annotated images).
What good output looks like: confidence **above 0.8**, both cameras, cameras agreeing **within about 3 mm**
(it flags anything over 5 mm), and height = cube size + (plate Z − PR[21].Z).
**Accuracy check (do this first):** put a cube with its centre over a marker centre by eye. Marker id k is at
sheet (47.5 + 65·(k mod 6), 51.0 + 65·(k div 6)) mm, so id 14 is at (177.5, 181.0) and id 9 at (242.5, 116.0).
`find` should report that within 2–3 mm.

## 9. Air picks through realarm (hover 50 mm, no contact)

```
python -m realcam plan --hover 50                       writes runs\realcam\airpick_*.json from the newest find
python -m realarm read-pr21 --file runs\realcam\POSREG.VA   (saved by sheet2robot) and set what it prints: realarm must assume the real PR[21]
python -m realarm dryrun runs\realcam\airpick_....json
python -m realarm run runs\realcam\airpick_....json --real --step      YOU: T1, override 10 %, deadman, type 'run on robot'
```
At each hover, look from two sides: **is the cup centred over the cube?** Write down the offset (for example
"red: cup 4 mm towards the robot"). If the offset is the same for every cube, the sheet -> robot touch is off,
so redo step 6. If it differs by camera or position, send the folder to Claude.
`plan` warns if a hover would need R[13] outside 0..150 or if a cube is outside the TOUCH box.

## 10. Wrist-camera assist (optional, keep it simple)

1. Put a cube exactly under the cup by eye, then raise the arm straight up to the hover height.
   `python -m realcam wrist-mark --colour red` saves that pixel as "under the cup".
2. `python -m realcam wrist-scale --colour red`. When it prompts, YOU move about +20 mm in X, then about +20 mm
   in Y, at the same height. It reads curpos, or you type it. This saves the px/mm map to `realcam\wrist.json`.
3. Later, at a hover: `python -m realcam wrist-centre --colour red` prints **MOVE BY dX dY**. You make that move.
   Use the same hover height as step 2.

## 11. First real picks (10 %, manual vacuum)

TOUCH today has no vacuum output, so `realarm` prompts you to switch the vacuum (`--vacuum manual`). The R[14]
cup lines are a draft and are not on the robot yet.
```
python -m realcam find
python -m realcam plan --pick --only blue               pick at the cube top, lift, then put it back where it was
python -m realarm dryrun runs\realcam\pick_....json
python -m realarm run runs\realcam\pick_....json --real --step --vacuum manual
```
Start with the biggest cube (blue 90 or 55), then green, then red.

## Footage to capture tonight

Everything goes under `runs\realcam\`. The status line shows a running count, MB written and GB free.
`record` only READS the robot: curpos at the record rate, plus R[10]..R[15] every 5th tick.

Recording keys, in the window or as console lines:
- **Space** or Enter: start a new episode with the current instruction.
- **1..9**: choose a preset instruction (the list is printed). `n put the red cube on the pad` starts an
  episode with that exact text.
- **g**: success. **f**: failure. Either one ends the episode. **e** ends it unlabelled.
- **q**: quit.

**1. Static scenes (50–100 arrangements), no robot needed.**
```
python -m realcam record --scenes [--set large]      (or scripts\realcam_scenes.bat)
```
Re-arrange the cubes and press Space. It saves synced full-resolution stills from A, B and the wrist, plus
`labels.json` (the `find` result as auto labels) and `*_labels.jpg`. Every 10–15 scenes, change the lighting
(lamp on/off, blinds, a torch from the side) and type a note such as `n lamp off`. Include cubes touching each
other, cubes at the sheet edge, cubes rotated about 45 deg, both cube sets, and a few scenes with no cubes.

**2. Pendant-jog demonstrations (T1, you jog; the system only records).**
```
python -m realcam record --still-every 5             (or scripts\realcam_record.bat)
```
Choose the instruction (1..9), press Space, jog a pick and place by hand on the pendant (vacuum by hand), then
press g or f. Aim for 10–20 demonstrations per task. Frames are 960x540 at 10 Hz, about 3 x 60 KB per tick,
so roughly 6 MB/s. Every frame carries the robot XYZWPR and the time on one clock.

**3. Everything during realarm test runs.** Run `record --auto-r10` in a second terminal. A new episode
starts each time TOUCH starts moving (R[10] -> 1) after at least 3 s idle. Mark g/f when a run ends.

Afterwards:
```
python -m realcam review runs\realcam\rec_...      contact sheet(s) contact_00.jpg ... in that folder
python -m realcam review runs\realcam\scenes_...
python -m realcam export runs\realcam\rec_...      LeRobot dataset via il.vla_dataset.write_episode (robot "lrmate");
                                                    without lerobot installed: the same columns as parquet + png (--fallback)
```
Raw format ("mcap-lite"): `meta.json`, `frames.jsonl` (one line per tick: t, episode, the file and time of
each camera frame, robot pose and registers), `episodes.jsonl`, `frames/<cam>/<i>.jpg`, and
`stills/<cam>/<i>.jpg`. The LeRobot state is [cup_x, cup_y, cup_z, vacuum, j1..j6]. Joints are not read and
are written as 0, and vacuum is 0 unless R[14] is in use. The action is the next frame's
[cup_x, cup_y, cup_z, vacuum].

## If something is off, send Claude

- the `runs\realcam\find_*` folder (or a scenes folder) (find.json, `*_raw.jpg`, `*_annotated.jpg`) and the newest `locate_*` folder
- `realcam\cams.json`, `intrinsics.json`, `poses.json`, `sheet2robot.json`, `colours.json` (and `wrist.json`)
- the console text, plus what you measured (for example "cup 4 mm off towards +X over red")

| Symptom | Likely cause / fix |
|---|---|
| camera won't open | replugged (run `list` again), USB bandwidth (one port each), another app has it open |
| fewer than 8 markers | re-aim, light, focus (`"focus"` in cams.json), glare, cubes or arm covering the sheet |
| reprojection > 1.5 px | sheet not flat, a wrong marker id, intrinsics badly off (delete intrinsics.json) |
| cube missing | `tune`; it's more than 25 cm off the sheet (outside the search area); shadows |
| cameras disagree > 5 mm | one camera knocked (`locate` again); shadow or reflection merged into the blob (`tune`) |
| constant offset in robot mm | redo `sheet2robot` (touch lightly at the exact centres) |

## Code: RealEyes (same shape as teamloop.SimArm.look())

```python
from realcam import RealEyes
eyes = RealEyes(cube_set="large")     # reads realcam/*.json; opens cams A and B once
eyes.look()   # [{"id": "red_block", "kind": "red", "x", "y" (robot mm), "height" (top, mm above PR[21]),
              #   "angle" (deg, -45..45), "size_mm", "t"}]
eyes.look_full()   # also sheet mm, confidence, flags, per-camera detail
eyes.close()
```
realarm and teamloop are unchanged. Any code that takes a `look()` source can use `eyes.look` where it now
calls `SimArm.look`. For example, a teamloop loop that asks `arm.look()` can be given a small wrapper whose
`look()` returns `eyes.look()` and whose `move()` builds a realarm plan. `RealEyes` never moves anything.

## Capture first, process later (no calibration needed to record)

1. `scripts\realcam_setup.bat` once, then `python -m realcam list` (or `list --assign A=1,B=2,wrist=0`).
2. Record. Calibration can wait:
   - `python -m realcam record --still-every 5` (add `--no-robot` if the robot link isn't up)
   - `python -m realcam record --scenes --no-robot`
   Get a few seconds where each pole camera sees the whole sheet with nothing on it.
3. Later (tonight or tomorrow): `python -m realcam process runs\realcam\rec_<time>` (or the scenes folder).
   It places each pole camera from the footage itself: the frames showing the most markers, re-solved per episode so
   a bumped camera is fine. It finds the cubes at each episode's start and end, works out which cube moved and how far,
   and writes `processed\` (poses.json, episodes.json or scenes.json, annotated pictures, summary.md).
   `--save-poses` keeps the poses for live use. Run `sheet2robot` whenever the arm is free, then `process` again
   to add robot X/Y.
4. Training data: `python -m realcam export runs\realcam\rec_<time>` writes the LeRobot dataset.

## Slight camera movement is fine

Every look (`find`, `RealEyes`, the recorder's labels) re-measures each pole camera's position from the sheet markers
in that very frame (when 8 or more are visible and the fit is good), so a pole that gets bumped or sags a little costs
nothing. With too few markers in view (cubes or the arm covering the sheet) it falls back to the pose saved by
`locate`. A moved SHEET is different: tape it down, and if it moves, run `sheet2robot` again (the cameras can't tell).

## Camera status for AUTO runs (`watch`)

realarm's AUTO mode stops the batch (parks the arm, keeps a held cube held) when the cameras can't be trusted. It reads
`runs/realarm/vision_status.json`, written by:

- `python -m realcam watch` (`scripts\realcam_watch.bat`) when you're not recording, or
- `python -m realcam record --status ...` while recording, since on Windows only one program can open a webcam.

Checked twice a second. It stops only when:
- no pole camera sees 6 or more sheet markers;
- a camera is **moving right now** (markers jump more than 3 px between checks, e.g. a wobbling pole). It's fine again
  once it has been still for a check;
- a camera has turned **more than 8°** since `locate` (slipped in its clamp: re-mount it and re-run `locate`).

Small drift (a degree or two) is just reported. Stopping the watcher writes `sheet_seen: false`, so AUTO can't carry
on without it.
