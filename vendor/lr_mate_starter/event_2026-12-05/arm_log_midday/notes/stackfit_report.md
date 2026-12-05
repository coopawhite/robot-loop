# STACKFIT: will the bricks fit together when the arm stacks them?

Read-only review of `robot-loop` as it is on `main` (commit 1825df7), read with `git show main:<path>`. Where the limits branch `chore/arm-limits-and-arm-rule` (b3d4b01) differs, it says so. Line numbers are for `main` unless marked otherwise.

## Summary (five lines)

1. Rotation is simple and mostly right: the wrist copies the brick's folded yaw at pick and turns to the fixed stack angle in the air, and a 2x4 never needs a re-grip. But corrections are added after folding, so a brick near ±90° can be refused part-way through a stack while it is still held.
2. The studs catch a brick released within about 4.75 mm (CAD). That works out to about 5° of pure yaw, or about 2° when there is also 3 mm of x/y error. The judge accepts 10 mm, and the measured pick error of 8 to 12 mm is two to three times too big. Accuracy is not enough yet, and x/y error is the main problem, not yaw.
3. Every brick is aimed at the nominal stack spot, not at the measured brick below it. On top of that, `main`'s vision cannot yet name khaki or tall bricks or measure a top, so `next_step` would stop before level 1.
4. Seating depends on `press` = 0 and a 0.3 s blow-off. There is no step that presses again after release, and the judge's 5 mm window is too loose to reliably catch a brick resting on 6.8 mm studs or half-seated.
5. Heights peak at 275.4 mm, which fits under both 300 and 500. But after placing levels 1 and 2, the empty cup sits only 25 mm above the tower, and its next straight move dives diagonally to the next pick. It will probably clip the tower.

---

## 1. Rotation

**How the yaw is measured.** `adapters/robot/vision.py`:
- `footprint()` takes the long-side angle of a `minAreaRect` around the colour blob in sheet millimetres (101-113).
- `blocks_in_frame()` uses a 180° period for anything not near-square (144). It then folds `angle + cal.rotation_deg` into (-90, 90] (116-119, 146).
- So a 2x4's yaw does come out in a 180° range.
- `merge()` keeps the **first** camera's angle and does not average the two cameras (179).

**Pick and place angles.** `domain/moves.py` `plan()`:
- Pick wrist angle: `a = block.angle + pick.angle` (32).
- Place wrist angle: `ta = target.angle + place.angle` (33).
- Both are absolute R[15] values. TOUCH2 adds R[15] to the taught R (`PR[20,6]=PR[21,6]+R[15]`, `TOUCH2_from_robot.LS` line 190).
- Since the cup is round, only the difference matters. The brick ends at `target.angle + place.angle − pick.angle`. The two angle corrections are redundant: both just bias the final yaw.

**Where the turn happens.**
- Move 1 (hover, cup off) brings the wrist to `a` in the air (35).
- Move 4 is one straight move at carry height. It travels to the tower and turns from `a` to `ta` at the same time (38).
- No turn happens while the brick or the cup touches anything.

**Target angle.** The place angle is the calibrated stack spot's `angle`. `stack.next_step` copies the spot with only a new surface (`domain/stack.py` 62). It is not the yaw of the brick below, which is never measured or used.

**Edges.**
- A brick at 85° going to −85° gives `a` = 85 and `ta` = −85: a 170° turn in the air. Both are within ±90, so this works.
- Because a 2x4 repeats every 180° and vision folds yaw into (-90, 90], any brick can be picked with the wrist at its own yaw, and any target in [-90, 90] can be reached.
- **No case needs a re-grip, and the code has no re-grip logic.**
- The weak point is that corrections are added **after** folding and nothing folds again:
  - A brick seen at 89° with `pick.angle` +3 asks for R[15] = 92. `Limits.allows` refuses it (`adapters/robot/calibration.py` 18-24, angle limit 23).
  - At move 1 that is harmless: the outcome is `move_failed` (`application/attempt.py` 62-64).
  - The same overflow on `ta` is refused at **move 4, with the brick held**. `attempt()` stops the plan there, suction stays on, and the brick hangs at carry height.
  - `stack_run` then counts a failure, looks again and runs the next attempt (`application/stack_run.py` 31-52). That attempt's move 1 is sent with `CUP_OFF`, so TOUCH2 turns suction off (lines 194-195) **over the next brick to be picked**, and the held brick drops.
  - The attended single-pick path checks the whole plan first (`application/robot_run.py` 148-151). `stack_run` does not.
- Issue #21 section 6 asks Alastair to read the stack spot's R from the pendant as "taught R (39.125) plus the brick's angle". `calibration.target()` reads `angle` as the R[15] offset (`calibration.py` 50-51). If 39.125 is not subtracted when it is typed in, a brick angle above about 51° gives a place angle beyond +90, and every place is refused.
- **Sign is unverified.** Vision measures counter-clockwise in WORLD. `TOUCH_V2.md` line 72 says to check which way R[15] = +20 turns. If the two senses are opposite, the turn doubles the yaw instead of cancelling it.
- **Cup on the wrist axis.** Rotation is about tool 1, which is the flange (`event_2026-12-05/README.md` 45). The cup is "stated" to be on that axis (`cell_model/cell.yaml` 82), but `cell/README_CELL.md` 107-110 says the 11.9 mm marker bias may partly be "a cup x/y TCP offset". A 4-point TCP is still open (136).
  - If the cup is off the axis by e mm, turning the wrist by Δ moves the cup by 2·e·sin(Δ/2).
  - For e = 3 mm and a 90° turn, that is 4.2 mm, which is already about the whole capture.

## 2. Accuracy needed

**Geometry** (`cad/README_CAD.md` 38-47, 56-57; `cad/parts.json` 2278, 2297-2300; `cad/build_parts.py` 51-57):
- Studs are 19.2 mm at the root, 6.8 mm tall, with a 12° taper.
- Sockets have 0.3 mm radial clearance, are 7.3 mm deep, and have a 2 mm lead-in chamfer.
- "Self-alignment: about 4.75 mm of capture", worked out as (9.9 + 2) − (8.155 − 1).
- Seated bricks sit flat on flat with a 0.26 to 0.29 mm gap (`event_2026-12-05/README.md` 73).
- `parts.json` 2300 says "robot cannot rotate parts; keep long axes parallel" (written before TOUCH2 had R[15]).
- The handover says "drop into place from about 5 mm off, but only a few degrees off in angle" (`HANDOVER_FOR_YOUR_CLAUDE.md` 268).

**Yaw.** The 2x4 studs sit at (±48, ±16) (`parts.json` D2 `studs_top_mm`, lines 410-431), so they are 50.6 mm from the centre. Each degree of yaw moves an end stud 0.88 mm, a little more than the 0.84 mm figure at 48 mm.

**Capture budget**, using the CAD 4.75 mm. This is geometric only and friction will eat into it:

| x/y error at release | yaw still allowed |
|---|---|
| 0 mm | about 5.4° |
| 1 mm | about 4.2° |
| 2 mm | about 3.1° |
| 3 mm | about 2.0° |
| 4 mm | about 0.8° |

A sensible working target is **≤ 3 mm and ≤ 2°** at release.

**Compared with the judge.**
- `judge.py` counts a brick as placed within `PLACED_MM` = 10 mm and a top within `SEATED_MM` = 5 mm (lines 7-9, 18-23), and it never checks yaw.
- 10 mm is twice the capture. A brick 6 to 10 mm off rests on its studs and should be judged by height alone, using a top measurement that `main` does not make (next paragraph).

**Compared with the measurements.**
- The real pick error is 8 to 12 mm before correction (`event_2026-12-05/README.md` 20).
- A pick offset carries straight into the place: the cup goes to the target as if it held the brick by its centre.
- `robot_loop` has no camera correction loop. `git grep servo` finds nothing under `robot_loop/`; the correction loop lives in the vendor kit.
- `main`'s `vision.py` uses a flat sheet homography. The README says this puts a brick's centre 20 to 40 mm off for tops 38 to 77 mm up (`event_2026-12-05/README.md` 81).
- `KINDS` has no tall brick (`vision.py` 32-38). `top` is set from that table instead of being measured (154). Tan reads as "orange" (README 78).
- So `next_step` cannot find a `khaki_tall_2x4` and `tower_stands` cannot pass (`stack.py` 37-42, 54-58).
- Kind names also disagree: `ORDER` and `blocks.json` use `off_white_2x4` (`stack.py` 11, `blocks.json` 4), while the brief and issue #21 say `yellow_2x4`. `PROJECT_HANDOVER.md` 96 says yellow is not seen by the colour finder.

**Verdict.** The current accuracy is not enough. In order, the biggest errors are:
1. Perception x/y. This needs height-corrected positions with `domain/camera.lift`, as `docs/workstreams/perception.md` 13 asks.
2. Any cup offset from the wrist axis. It changes with the wrist angle, so a fixed `dx`/`dy` cannot learn it away.
3. Aiming at the nominal spot instead of the brick below.
4. Yaw error. It matters only once x/y is under about 3 mm.

Exploration makes this worse. The learn suite explores ±10 mm (`cmd/run_robot.py` 18; `cmd/run_fake.py` 44), and `explore()` shifts the pick (`moves.py` 44-47), which shifts the placed brick by the same amount, about twice the capture.

## 3. Seating

**How the plan presses the brick home.**
- Place height is `surface + height − press` (`moves.py` 19-21).
- `Correction.press` defaults to 0 (`domain/model.py` 60). `policies/v0.json` has no `press`, and `learn.train()` never learns `press` or any place correction (`domain/learn.py` 33-38).
- So the cup lets go exactly where a seated brick's top would be. If the studs are stuck on the chamfer, the plunger takes up the extra 2 to 7 mm. It has about 35 mm of travel, but its force is unknown.
- `GRIP_PRESS_MM` is 5 mm (`moves.py` 11), not the kit's 15 mm (`docs_last_night/00_READ_ME_FIRST_Cooper.md` 68).
- Suction stays on during the descent because the valves change only after the arm arrives (`TOUCH_V2.md` 70).
- Then TOUCH2 gives RO[3] off, RO[2] on for 0.3 s, then off (`TOUCH2_from_robot.LS` 203-206), with the cup still on the brick. Move 6 lifts straight up (`moves.py` 40).

**Is there a "press again" step?** No. `Body.move` could do it with `(tx, ty, lower, CUP_OFF, ta)`, but `plan()` has no such move.

**Do the docs agree that pressing helps?** No. Both handovers say the cup's spring **cannot** press parts home and that they must seat under their own weight (`HANDOVER_FOR_YOUR_CLAUDE.md` 268; `PROJECT_HANDOVER.md` 110). Alastair now says they slide home if pressed. Issue #21 section 5.3 asks him to measure exactly this (`seat_press_mm`).

**Does anything check seating?** Only the judge's height check:
- `not_seated` when the top is more than 5 mm high (`judge.py` 19-21). The spec agrees (`docs/specs/stacking.md` 72), and the test uses +6.8 mm (`tests/test_stack.py` 44, 109).
- A brick sitting on the stud tips is about +6.8 mm. Partly in the chamfer it is less. Tipped with one end seated, the top centre is about +3 to 4 mm, which reads as **placed**.
- The margin between 5 and 6.8 mm is smaller than the 5 mm top accuracy the spec asks of perception (`stacking.md` 78).
- `look()` runs right after move 6, with the cup 25 mm above the brick it just placed (`attempt.py` 65). `README_CELL.md` 111-112 records a cup hiding part of a cube's top and causing a 35.6 mm error.

**What happens when a brick is unseated?** There is no recovery.
- `stack_run` counts a failure and looks again (`stack_run.py` 49-52).
- `tower_stands` then fails on the top height (`stack.py` 42), so `next_step` returns None and the run pauses for a reset (`stack_run.py` 37-38).

## 4. Where the cup lands on a studded top

**In the code:**
- The cup aims at the brick's centre plus the pick correction (`moves.py` 32).
- A 2x4 only has its four end studs, at ±48 mm, so there is a flat middle (`README_CAD.md` 47).
- The cup's 42 mm lip has 20 mm of room along the brick and 10.2 mm across it (`parts.json` D2 487-489, D7 1436-1438). Across is 32 − 0.8 chamfer − 21.
- `blocks.json` keeps one figure, `cup_room_mm` 10.2, for all four bricks (`blocks.json` 10 and the others). `BlockKind.cup_room` is a single number (`model.py` 32).
- The fake arm uses it as a circle radius (`adapters/fake/world.py` 69). The Isaac touch rule uses 10.0 (`adapters/isaac/touch.py` 22 on `main`).

**What issue #21 asks.** Section 5.2 asks for separate long and across values (5 to 20 mm along, 5 and 10 mm across). The model has nowhere to keep two values, so keep the across figure, which is the smaller one.

**The risk.** An across-wise pick error of 8 to 12 mm is right at the 10.2 mm room. It risks a poor seal or the lip catching the top chamfer before stacking even starts.

## 5. Height budget

Heights are mm of the cup lip above PR[21] (`moves.py` 3). Carry height is `max(surface, block.top − height, other tops) + height + 25` (`moves.py` 12, 24-26).

| Step | Carry | Place (press 0) |
|---|---|---|
| Level 0, khaki | 178.6 | 76.8 |
| Level 1, khaki | 178.6 | 153.6 |
| Level 2, yellow | 217.0 | 192.0 |
| Level 3, yellow | 255.4 | 230.4 |

- Pick hovers: yellow 83.4, khaki 121.8 (`grip_height` + `hover_mm` 50, `policy.py` 14).
- Unstacking the top brick: hover 275.4, grip 225.4. That is the highest point in the plan.
- All fit under 300 and 500. The old 150 would refuse every carry from level 0 up.

**Where 300 and 150 are still set.**
- On `main`, the limits are still 300: `calibration/robot.json` 19, `calibration/fake.json` 3, `robot.example.json` 3, `adapters/isaac/touch.py` 12.
- On the branch these become 500 with the box X −510..160, Y 150..745 (branch `calibration/robot.json`, `touch.py` 10-12). `fake.json` and `robot.example.json` also change.
- Remaining 150s on the branch are all vendor or history text, not code:
  - `vendor/lr_mate_starter/HANDOVER_FOR_YOUR_CLAUDE.md` 138
  - `event_2026-12-05/robot/TOUCH2_from_robot.LS` 181 (the old read-back, still line 9 `R[13]>150`)
  - `cell_model/cell.yaml` 103
  - `event_2026-12-05/cell/build_cell.py` 420
  - `SATURDAY_RUNBOOK.md` 33 and `HACKATHON_CUBES.md`
- `tests/test_robot.py` 219 uses 300 for its own test box, which is harmless.
- The domain layer has no height constant besides 25 and 5.
- Issue #21 section 2 still says "the laptop keeps its own limit of 300 mm", and section 6 still gives the old box (X −505..105, Y 185..695).

**Path clash, the biggest height-related risk.**
- Move 6 leaves the empty cup at that step's carry height, only 25 mm above the new tower top (`moves.py` 26, 40).
- The next attempt's move 1 is one straight line down to the hover over the next loose brick (`moves.py` 35). No travel move or rise comes first (`stack_run.py` 31-43).
- **After level 2:** the cup goes from 217 to 83.4 and drops below the 192 mm top after 19% of the horizontal distance. To clear the brick it must first travel 53 mm (across) to 85 mm (along). That needs the next pick to be at least 283 to 454 mm away.
- **After level 1:** it needs 202 to 324 mm.
- `calibration/fake.json` puts the free spots about 256 mm from the stack spot. With spots like these the cup would hit the tower's top edge.
- The fake world cannot show this: it seats any brick within 32 mm and ignores angle (`fake/world.py` 13, 56-61).

## Recommendations

### Needed before the first real stack

1. **Perception gives real kinds, height-corrected x/y, measured top and yaw.**
   - Where: `adapters/robot/vision.py` (perception stream #16).
   - Agree one name for the short brick (`off_white_2x4` or `yellow_2x4`) across `stack.ORDER`, `blocks.json` and issue #21.
   - Test: the issue #21 section 7 fixtures give x/y within 3 mm, top within 2 mm and yaw within 2° on `scatter` and `tower_2..4`.
2. **Never send a plan that cannot finish.**
   - Where: in `moves.plan`, fold `a` and `ta` into [−90, 90] with a 180° period after adding corrections. In `stack_run`/`attempt`, check every move against `limits` before move 1, as `robot_run.py` 148 does.
   - Test: a brick at 89° with `pick.angle` +3 plans R[15] −88. An attempt whose place angle is out of range sends no move at all (fake body records zero moves).
3. **Travel above the tower before going down.**
   - Where: in `moves.plan`, make the first move `(x, y, carry, CUP_OFF, a)` and only then the hover and grip.
   - Test: a unit test that, for consecutive stack steps on `fake.json`, the cup never passes below `top + 10` within 64 + 21 mm of a seen block's centre.
4. **Aim each place at the brick below, not the nominal spot.**
   - Where: in `stack.next_step`, for levels ≥ 1, take the target's x/y from the measured top brick and its angle from that brick's yaw, folded to the nearest equivalent of `spot.angle`.
   - Test: with the tower top seen at spot + (3, −2) mm and 2°, the step's target equals that.
5. **No exploration on stacking places.**
   - Where: `run_robot` and `run_fake` for `--task stack`. Use `explore_mm` ≤ 2, or explore only on level 0.
   - Test: a policy test that stack learn runs never draw more than 2 mm.
6. **Seat and check.**
   - Where: in `moves.plan`, add an optional press after release, `(tx, ty, place_h − k, CUP_OFF, ta)` then up, with k set from Alastair's measurement. Lower `judge.SEATED_MM` to about 3 mm once perception tops are good to 2 mm.
   - Test: in `tests/test_stack.py`, a brick at +4 mm is `not_seated`, and a plan with `press_again` > 0 has the extra move.
7. **Move clear of the cameras before judging.**
   - Where: in `attempt()`, add a park move clear of both camera views before `look()`, or make move 6 go there.
   - Test: on a fake body, the last move before `look()` is the park pose.
8. **Handle a cup offset from the axis if the measurement shows one.**
   - Where: `RobotBody.move`, using a tool x/y offset from calibration, rotated by R.
   - Test: a unit test showing the commanded flange moves by −R(θ)·e.

### Nice to have

- Learn place corrections and `press` per `kind@level` (`learn.py` 33-38).
- Add a yaw check to `judge`.
- Average the cameras' yaw on the doubled angle (`vision.py` 179).
- Split `cup_room` into along and across (`model.py` 32, `blocks.json`).
- Teach the fake world angle, stud capture and the cup-on-tower clash, so rotation and seating failures show up off the robot.
- Update the vendor text that still says 150.

## Ten-minute checks at the robot (pendant and calipers)

1. **Rotation direction.** At T1, set R[15] to +20 and run one TOUCH2 move, or jog WORLD R+. Seen from above, does the cup turn anticlockwise? Vision assumes anticlockwise is positive.
2. **Is the cup on the axis?** Put the cup tip just above a pencil cross on paper and jog WORLD R through ±90°. Measure how far the cup centre wanders; half of that is the offset e. Anything over 1 mm matters.
3. **Capture by hand.** Put a brick on a brick:
   - shifted 2, 4 and 6 mm along and across (measure with calipers on the side faces), then let go from about 1 mm above
   - turned 2°, 4° and 6°, then let go the same way.

   Note which seat under their own weight. Repeat the ones that fail by pressing with the cup, jogging 5, 10 and 15 mm past first touch. This also answers issue #21 section 5.3.
4. **Seated against resting on studs.** Use calipers to measure the two-brick height when seated and when resting on the studs (expect about 6.8 mm difference), and once with one end seated.
5. **Zero and grip press.** At R[13] = 0 over the sheet, is the cup lip just touching or already squashed, and by how much? Then find the smallest press past a brick's top that still seals and lifts it. The code uses 5 mm; the kit used 15 mm.
6. **Stack spot angle.** Write down the pendant R at the stack spot. The value that goes into `calibration/robot.json` `stack.angle` is R − 39.125.
