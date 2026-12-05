# Build loop: tell the robot what to build (5 Dec 2026)

You type (or say) a sentence like "build a tower 2 high". The loop:

1. **Looks** with pole cameras A and B: which bricks, what colour, where.
2. **Checks** the cell (the "doctor").
3. **Designs** the build on the 32 mm stud grid and prints the plan.
4. **Each brick:** makes a plan file, dry runs it on the pretend controller, then (T1 only) does the real run. Every plan starts and ends at park (120, 440, 300), clear of the cameras. The cameras look, and the doctor decides what to do next (see the outcomes table below).
5. **Says** how many bricks are in place and how far off they are. What it learns (aim offsets, press depth) is saved for next time.

Nothing has run on the real arm yet. It has only run on the pretend cell.

> **T1 is CURRENTLY PAUSED.** Real runs are paused until the collision guard is installed (issue #73). Until then the T1 files stop straight away. DRY and SIM still work.

## The files (all in `scripts\`)

| File | What it does | Moves the arm? |
|---|---|---|
| `BUILD_LOOK.bat` | Cameras only: lists every brick it sees | No |
| `BUILD_DOCTOR.bat` | Checks before a session: cameras, sheet markers, bricks in reach | No |
| `COLOUR_TEACH.bat yellow` | Measures one brick colour (asks if you leave it off) | No |
| `BUILD_SIM.bat "..."` | Pretend cell: no cameras, no robot | No |
| `BUILD_DRY.bat "..."` | Real cameras, dry runs only | No |
| `BUILD_T1.bat "..."` | **Builds it on the real arm** | **Yes, T1 + deadman** |
| `BUILD_VOICE_T1.bat` | Say it, then build it on the real arm | **Yes, T1 + deadman** |
| `BUILD_PRACTICE_T1.bat 3` | Self-training: small tasks, learns from each | **Yes, T1 + deadman** |
| `BUILD_EVALUATE_T1.bat 3` | The fixed test: tower of 2, three times, nothing learnt | **Yes, T1 + deadman** |

If you leave the sentence off, the SIM, DRY and T1 files ask for one. Press Enter to use the default. Add `--servo` to any T1 file to use the camera nudge at each hover. It's off by default because it's not yet proven on the real arm.

## How the T1 files ask you to go on

**Nothing moves until you type `yes`.**

- **BUILD_T1 and BUILD_VOICE_T1:**
  1. The cameras look. Nothing moves. Only if they can't see the sheet does it ask "park first?". Type `yes` to park (a real move).
  2. It prints the plan. You **type `yes`** and press Enter. Anything else cancels.
  3. It parks and looks again. Then each brick gets its own dry run and 5 s countdown. Hold the deadman.
- **PRACTICE and EVALUATE** each ask their own `yes` first. So do "undo last" and "knock it down".
- **Voice never counts as a yes.** You always type it.
- **Any stopped run ends the session at once, with no retry.** That covers letting go of the deadman, a readback stop and a failed park.
  - It may then ask for one more `yes`. That one switches the cup off (`tools\cup_off.py`, T1 with the deadman).
  - If you don't say yes, switch the cup off on the pendant (R[14] = 0).

**Before every session, run `PARK_CLEAR_T1.bat` by hand.** The session's first park goes diagonally from wherever the arm is.

**Pendant checklist, every time:** TOUCH2 running, T1, override 10 %, nothing on the cup, arm parked, cameras clear.

## The order to try things

0. `PARK_CLEAR_T1.bat` by hand, so the cup is clear of the cameras.
1. `BUILD_LOOK.bat`: are all 4 bricks there, with the right colours?
2. `BUILD_DOCTOR.bat`: it should say "cameras and cell: OK".
3. `COLOUR_TEACH.bat yellow` with only the yellow bricks on the sheet. Then `COLOUR_TEACH.bat khaki` with only the khaki ones. Then run `BUILD_LOOK.bat` again.
4. `BUILD_SIM.bat "build a tower 2 high"`: shows the sentence is understood.
5. `BUILD_DRY.bat "build a tower 2 high"`: every plan should say dry run PASSED.
6. `BUILD_T1.bat "move the yellow brick 2 studs right"`: a single brick moved.
7. `BUILD_T1.bat "build a tower 2 high"`
8. `BUILD_T1.bat "build a wall 4 bricks long"`
9. `BUILD_T1.bat "build an arch"`

Do each one in DRY before you do it in T1. Steps 6 to 9 have to wait until the collision guard is in.

## Sentences it understands (checked)

- **Towers:** build a tower 2 high · build a tower 4 bricks high · make a tower four high · tower of 3 with yellow on top · 4 brick tower, khaki on the bottom · put the yellow brick on top of the khaki one · stack them
- **Walls and rows:** build a wall 2 long · build a wall 4 bricks long · build a wall 2 long 2 high · build a wall 3 long turned 90 degrees · a row of 2 yellow bricks · lay out four bricks in a line
- **Arches:** build an arch (two khaki pillars and a yellow brick on top) · add an arch (on top of or next to what's already there)
- **One brick:** move the yellow brick 2 studs right · move the khaki brick to the left (that's 100 mm) · move the yellow brick 5 cm towards the robot · move the yellow brick back to the middle · rotate the yellow brick 90 degrees · rotate the yellow one 45 degrees clockwise · turn the khaki brick around
- **Where:** build a tower at 100, 450 (robot X, Y) · build a tower 3 high on the baseplate
- **Undo:** knock it down · take it apart

It can't build these, and it says why: "move the yellow brick" (it asks "Where should I move it?"), "build a tower 9 high" (8 is the most), "build a pyramid" (it can build a tower, wall, arch, house or row). "Build a house" parses, but it needs 11 bricks.

## What each outcome means and what the loop does

| Outcome | Means | The loop then |
|---|---|---|
| placed | Brick is where it should be | Next brick. Small errors are still learnt. |
| misplaced | Landed off target | Learns the offset, picks it up and places it again |
| not seated | Sitting on its studs, too high | Pushes it down with the empty cup, and presses 1 mm harder at that level from then on. If it's still high, it re-places it. |
| not lifted | Cup didn't pick it up | Tries again. The 2nd time it presses 1 mm harder and tries another grip. Then: check the cup seal and the air. |
| dropped | Fell off the cup on the way | Finds it again and carries it slower |
| knocked | Bumped the build | Takes a fresh look, takes off the bricks above the one that moved, and rebuilds from there |
| refused | Planner or dry run said no | Looks once more, then stops and says why. **Nothing went to the robot.** |
| not seen | Cameras couldn't tell | Parks and looks again, up to 2 times, then stops |
| move failed | A real run stopped (deadman let go, e-stop, readback, park failed) | **Ends the session at once, no retry.** Offers the cup-off, but only after a typed yes |

**It always stops** when the same brick fails 3 times, or 3 steps in a row go wrong.

**About "left" and "right":** everywhere, left means robot +X. That's your left when you stand across the sheet, facing the robot.

## Limits

- **Height:** no brick top, and no carried brick, above 500 mm over the sheet (R[13] in TOUCH2). The pendant must have TOUCH2 with the 500 limit.
- **Reach:** every brick must be inside the TOUCH2 box (X -510..160, Y 150..745), at least 30 mm in from the edge. The far corners are out of reach when the arm is high.
- **Y limits:**
  - On the real arm, nothing goes past **Y 500** (the +Y handrail, issue #73).
  - Picks and places stay below **Y 620** in every mode (the camera poles).
  - DRY allows up to 620, so a DRY pass past Y 500 will still be refused in T1. Build near the robot.
- **Wrist:** it turns only in place, up at the safe turn height. That's 300 mm, or the tallest top plus clearance if that's higher.
- **Inventory:** today that's 2 yellow short (D2) and 2 khaki tall (D7). So a tower or wall can be 4 bricks at most, an arch takes 3, and a house can't be built. The parser allows up to 8.
- **Joints:** bricks in a course go 2 mm apart (the planner won't put one within 2 mm of a neighbour). The studs self-align from about 4 to 5 mm off. Real error before camera correction is 8 to 12 mm, so the first T1 builds may need retries.
- **"Left" in a sentence:** **robot +X**. That's your left when you stand across the sheet, facing the robot.
  - In DRY, "move the yellow brick 2 studs left" should show "move to x ..." 64 more than the brick's x.

## Where the logs go

- **SIM, DRY, LOOK, DOCTOR:** a copy of the window goes to `runs\build_<name>_<time>.txt`. Colour teach goes to `runs\colour_teach_<colour>_<time>.txt`.
- **Every run:** a folder `runs\buildloop\build_<name>_<time>\` with:
  - `log.txt` (plain words)
  - `steps.jsonl` (everything)
  - `summary.csv`
  - `plans\` (each plan file and its `_dryrun.txt`)
  - the camera pictures
- **T1 files:** there's no window copy, because the real run has to own the window. Read `runs\buildloop\build_t1_<time>\log.txt`. Each real run's own log is the newest folder in `runs\realarm\`.
- **Memory:** `runs\buildloop\memory.json` (the pretend cell uses `memory_sim.json`). Test scores go to `runs\buildloop\evaluations.jsonl`.

## When things go wrong

| You see | Do this |
|---|---|
| "camera A (index 1) did not open" | Replug the USB, then run `python -m realcam list`, then BUILD_LOOK again |
| "sees only N sheet markers" | Something's on the sheet edge, or the cup's in view. Park (PARK_CLEAR_T1.bat), then look again |
| "camera X has turned N deg" | Tighten the camera, run `python -m realcam locate`, then BUILD_DOCTOR |
| Wrong colour, or khaki called yellow | COLOUR_TEACH for each colour, one colour on the sheet at a time |
| "I can't build that with the bricks I see" | Put the bricks it names on the sheet, inside the box. Or ask for something smaller |
| "too tall" | Ask for fewer bricks, or use the short ones |
| "dry run FAILED ... Nothing was sent to the robot" | Nothing moved. Send Claude the log |
| The countdown ran out and nothing moved | Hold the deadman: the arm only moves while it's held. Check T1 and TOUCH2 are running |
| Lands off by about 10 mm every time | Normal before learning. Run BUILD_PRACTICE_T1, or try `--servo` |
| It stops: "failed 3 times" or "3 in a row" | Look at the cell, fix it, and start again. Send Claude the log |
| "Real runs are paused until the collision guard is installed (issue #73)" | Nothing moved. Use DRY and SIM until Claude says the guard is in |
| "would go past Y 500" or "past Y 620" | Ask for it nearer the robot, e.g. "build a tower at -150, 400" |
| "The cameras can't see the sheet properly ... Park the arm ... first?" | Type `yes` to park (a real move, hold the deadman). Or close the window and run PARK_CLEAR_T1.bat |
| "Stopped ... nothing more will move" | That session is over. Check the cup is off, then start a new session |
| Anything odd | Let go of the deadman, then send Claude the log folder name |
