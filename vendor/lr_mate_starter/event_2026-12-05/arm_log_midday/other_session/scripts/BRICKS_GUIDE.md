# Bricks: find, rotate, place and stack (5 December 2026)

The kit can now find the printed toy bricks with the two pole cameras, plan pick, turn and put-down moves (including stacks), and dry run them on the pretend controller before anything goes to the robot. Each real move still goes through TOUCH2 (R[11] to R[15]) with the same gates as the cube runs: dry-run proof, deadman start, readback stop and the TOUCH box.

Nothing in this work has run on the real arm or the real cameras yet. It has only been tested on synthetic camera pictures and the pretend controller.

## The three files to double-click

All three are in `scripts\`. Each writes a log to `runs\bricks_<what>_<time>.txt`.

| File | What it does | Moves the arm? |
|---|---|---|
| `BRICK_FIND.bat` | Looks with cameras A and B and lists every brick: its kind, robot X Y, yaw and top height. Pictures with the outlines drawn on go to `runs\realcam\bricks_<time>\`. | **No** |
| `BRICK_ROTATE_T1.bat` | Find → plan (pick the brick nearest the sheet centre, turn it 90°, put it back in the same spot) → dry run → **real run**. | Yes, T1 with the deadman |
| `BRICK_STACK_T1.bat` | Find → plan (put the next-nearest brick on the brick nearest the sheet centre, studs into sockets) → dry run → **real run**. | Yes, T1 with the deadman |

The two T1 files work exactly like `RUN_PICKS_T1.bat`:

- **Starting the file is your approval.**
- The real run happens only if the dry run of that same plan file passed. If finding, planning or the dry run fails, the window says "Nothing was sent to the robot" and stops.
- After a 5-second countdown, the arm moves only while you hold the deadman. Release it or press the e-stop to stop.
- The cup is switched by TOUCH2 (`--vacuum none`).

**Before you start:** TOUCH2 running, T1, override 10 %, nothing on the cup, and the arm somewhere above the sheet.

### Options

Type these after the file name in a Command Prompt, from the kit folder:

- `scripts\BRICK_ROTATE_T1.bat 45` turns the brick by 45° instead of 90°. Positive is anticlockwise, seen from above.
- `scripts\BRICK_STACK_T1.bat 3` builds a tower of three.
- Add `--white` to look for white bricks too. See the limits below.
- Add `--servo` to use the camera nudge at each hover, as in the cube runs. It's **off by default** for bricks because the servo code was still being changed today.

### Typed commands

If you'd rather type each step:

```
python -m realcam bricks find                         (add --white for white bricks on a dark mat)
python -m realcam bricks plan rotate --brick 2 --deg 90
python -m realcam bricks plan move --brick 1 --to -190,440 --yaw 90      (robot X,Y and robot yaw)
python -m realcam bricks plan move --brick 1 --to-sheet 215,120 --deg 45 (sheet mm, turn by 45)
python -m realcam bricks plan stack --top 2 --base 1                     (one brick on another)
python -m realcam bricks plan stack --count 3                            (tower of three)
python -m realcam bricks plan build --spec my_wall.json
python -m realarm dryrun runs\realcam\brick_rotate_<time>.json
```

The `--brick` number is the number that `bricks find` prints, or you can give the id, such as `tan_D2_1`.

## What to expect

**Find** takes about 1.5 s per brick. It prints lines like this:

```
1. tan_D2_1  128x64x38.4  sheet (119.9, 100.0) yaw 20.0  ROBOT X -99.2 Y 391.2 yaw -20.1  top 38.8 mm above PR[21]  conf 0.99  cams 2  disagree 0.3 mm
```

- On synthetic pictures, the position error was under 1 mm and the yaw error under 0.5°. Real cameras will be worse.
- A "cameras disagree" warning, or a brick seen by only one camera, means **don't trust it**. Check the annotated pictures.

**Plan** prints:

- each brick move,
- the wrist angles (R[15] at pick → R[15] at put-down),
- the top height,
- an estimated real time. A single rotate or a one-on-one stack is about 17 to 22 s, and a tower of three about 50 s, at about 38 mm/s plus 1 s per move.

If the planner refuses, it says why and writes nothing.

**What the arm does** for each brick:

1. It goes up to one travel height.
2. It moves over the brick and comes straight down onto the flat middle of the top, pressing 15 mm (cup spring).
3. Suction comes on. It goes back up to the travel height.
4. It moves across, turning the wrist as it goes.
5. It comes straight down and presses 14 mm (this seats the studs when stacking). The cup lets go with a blow-off puff, then the arm goes back up.

The travel height is chosen so that the carried brick's bottom clears every brick near its path, studs included, by 10 mm.

## Limits (the planner refuses these and says why)

- **Height limit:** TOUCH2 takes the cup to 150 mm above the sheet at most (R[13]).
  - D2 towers can be three high at most (top face 115.2 mm). Four (153.6 mm) is refused.
  - A D7 on two D2s is also too tall.
  - The planner also refuses any move where the carried brick can't clear what's near its path. Example: carrying a D7 past a two-high stack. Do the tall brick first, or move things apart.
- **Wrist:** R[15] goes from -90 to +90. A 2x4 looks the same after half a turn, so a 90° turn is always possible. The planner uses the smallest equivalent turn: a turn of 135° is done as -45°.
- **Stud grid:**
  - When stacking, the top brick lines up with the one below at 0° or 180°, centred or shifted by whole studs.
  - Every stud under the top brick must go into a socket. For example, D2 on D2 works centred or shifted 32 mm, and a D1 2x3 on a D2 needs a 16 mm shift.
  - Nothing stacks on a D4 cap or a brick with no studs.
  - Crossing at 90° (`--cross`) is allowed by the geometry but hasn't been tried on real bricks.
- **Spacing:**
  - Keep bricks at least about 15 mm apart, or the camera sees two touching tan bricks as one blob.
  - A put-down spot must be 2 mm clear of its neighbours.
  - A turn that would swing into a neighbour is refused.
- **D7 standing on end:**
  - It's found (kind `D7_end`) and can be moved or turned on the sheet.
  - It's 128 mm tall, so the arm can only carry it about 22 mm clear of the sheet.
  - Nothing stacks on it, and it stacks on nothing.
- **Stacks the arm didn't build:** the finder assumes every brick sits on the sheet. Two stacked tan D2s look exactly like one D7 lying flat (same outline and height), and are reported as a D7. Don't ask it to unstack.
- **Cubes:** the tan colour range is close to the orange cube's. Take the 60 mm cubes off the sheet while working with bricks.
- **White bricks:** a white brick on the white A3 sheet can't be told apart by colour (brick H19 S66 V254, sheet H20 S50 V254), so white is **off by default**.
  - If you need white bricks, put them on a dark mat (black card or a mouse mat) in the middle of the sheet and use `--white`.
  - Leave most of the sheet's markers uncovered so the cameras can still find their poses.
  - A cheap edge or shadow method wasn't reliable enough to rely on.
- **E1 to E3 robot parts:** they're in the brick list, but the cameras can't tell their front from their back.

## Things to watch on the first real tries

1. **Which way the wrist turns.** On the first rotate, `R[15] = +90` should turn the brick anticlockwise seen from above (robot +X towards +Y). If it turns clockwise, set `"wrist_sign": -1` in `realcam\bricks.json` and run the dry run again. For a 90° turn of a 2x4 it makes no difference; for 45° it does.
2. **The turn on the spot.** A rotate in place is a wrist-only move at the travel height. TOUCH2 does it as an L move with no change in X Y. Watch that it looks smooth at 10 %.
3. **The seal.** The cup lands on the D2's flat middle, which has 10 mm of room each side. Check that it holds the brick when lifting (typical prints: D2 about 80 g, D7 about 140 g).
4. **The colours.** If find misses tan bricks or picks up the aluminium plate, sample the real HSV and adjust `colours.tan` in `realcam\bricks.json`. The current range is H 13 to 23, S 126 to 210, V 128 to 225. The aluminium plate is H16 S119 V123.

## Build file example

The `at` value is the brick centre in mm, measured from the origin along the origin's yaw. `yaw` is 0, 90 or 180 relative to the origin's yaw. Placements go in order, and each one lands on whatever is already there.

```json
{"name": "little wall", "origin": {"x": -199, "y": 441, "yaw": 90},
 "placements": [
   {"kind": "D7", "at": [0, 80], "yaw": 0},
   {"kind": "D2", "colour": "tan", "at": [0, 0], "yaw": 0},
   {"kind": "D2", "colour": "tan", "at": [32, 0], "yaw": 180}]}
```

- `"origin_sheet": {"x": 215, "y": 150, "yaw": 0}` uses sheet mm instead of robot mm.
- `"surface": "baseplate"` builds on a D5 baseplate centred on the origin. The cameras don't look for it, so put it there yourself.

## Files changed or added

Copies of all of these are in `files\`, with the same folder layout as the kit.

| File | |
|---|---|
| `realcam/find.py` | Brick finder added. The cube finder works as before. |
| `realcam/geometry.py` | `box_corners` added |
| `realcam/synth.py` | Draws bricks (boxes), tan, white and a dark mat, for tests |
| `realcam/bricks.json` | **New.** Brick kinds (sizes, studs, sockets, masses), colours, `wrist_sign` |
| `realcam/__main__.py` | `python -m realcam bricks find / plan` added |
| `realarm/brickplan.py` | **New.** The planner |
| `tools/run_bricks.py` | **New.** What the three .bat files run |
| `scripts/BRICK_FIND.bat`, `BRICK_ROTATE_T1.bat`, `BRICK_STACK_T1.bat` | **New** |
| `tests/test_bricks.py` | **New.** 16 tests. `VERIFY_NEW_CODE.bat` already runs it. |

`realcam/servo.py`, `realcam/cameras.py` and `realarm/runner.py` were not touched.
