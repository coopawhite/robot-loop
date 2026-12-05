# Run sheet: brick shuffle step 4

Made 2026-12-05 13:14 | plan 4e216092e520740c | settings 850fe9adc94c86a2 | profile **touch** | layout **legacy_photo** | TOUCH v2 DRAFT (R[14] cup, R[15] angle)

**Validation: PASSES every laptop check.** 8 moves, about 30 s at the plan speeds (the real arm runs at TOUCH's own speed x the pendant override).
**Pretend controller dry run:** OK (10/12 steps, worst readback 0.0 mm) - all steps done

## Warnings
* challenge/plan_schema.json found but the jsonschema package is not installed: checked by realarm's own rules only

## Before the first move (operator: Alastair only)

1. Controller in **T1**, override **10 %** for the first run (never above 25 % with people near).
2. Pendant in hand: deadman held + SHIFT held for the whole run. **Letting go is the stop.** The laptop's Ctrl+C / STOP only sets R[10] = 0: it does not stop a move already under way.
3. Taped zone clear, e-stop tested this morning, cart wheels locked.
4. TOUCH selected and running (R[10] = 0). Read **PR[21]** on the pendant: the laptop expects Z = -325.0 and W, P, R = -180, 0, 39 (it checks and refuses if not).
5. Tool: the laptop assumes the cup tip is **245 mm** from the flange (config/cell.json says 140.0). UTOOL must be the cup tip.
6. Limits used: profile touch: TOUCH's box x -510..160, y 150..745, cup z up to 500 mm above the plate; TOUCH: R[13] 0..500 mm above PR[21].Z (= 0..500 mm above the plate if PR[21].Z is 0 mm above it: NOT KNOWN, read PR[21]).
7. Type `run on robot` at the laptop when asked (typed only; speech never approves real motion).

## Steps

R[11] = X, R[12] = Y, R[13] = height above PR[21].Z; TOUCH answers R[10] = 2 (done) or 9 (refused). The pendant POSITION screen (WORLD, UTOOL = cup) should read the target X / Y / Z after each move. Joints are the laptop's IK estimate (the real controller picks its own configuration).

| # | what | target X, Y, Z (mm) | R[11] / R[12] / R[13] / R[14] cup / R[15] angle | J1..J6 approx (deg) | J5 margin | status | abort point |
|---|---|---|---|---|---|---|---|
| 1 | pick: hover over yellow_2x4 (pick the yellow brick) | -120, 360, -248 | -120 / 360 / 77 / R[14] 0 / R[15] -60 | 108, 6, -61, 0, -29, -129 | 29.3 | OK | STOP here if the cup is not centred over the target (camera or tool error) |
| 2 | pick: descend 50 mm to contact | -120, 360, -298 | -120 / 360 / 27 / R[14] 0 / R[15] -60 | 108, 14, -70, 0, -20, -129 | 19.6 | OK | let go if the cup will hit an edge or the cube moves; the plunger takes up to 35 mm |
| 3 | **vacuum ON** | - | R[14] = 1 | - | - | touch v2 DRAFT (pretend only until the lines are on the robot) | stop if the cube does not follow |
| 4 | dwell 0.1 s | - | - | - | - | OK | - |
| 5 | pick: rise to 60 mm above | -120, 360, -238 | -120 / 360 / 87 / R[14] 1 / R[15] -60 | 108, 4, -59, 0, -31, -129 | 21.6 | OK | if the cube did not come up with the cup (pick) or came up with it (place), stop and re-look |
| 6 | place: hover over yellow_2x4 (put it down at (-330, 470), angle 30) | -330, 470, -247 | -330 / 470 / 78 / R[14] 1 / R[15] 30 | 125, 28, -52, 0, -38, -56 | 31.3 | OK | STOP here if the cup is not centred over the target (camera or tool error) |
| 7 | place: descend 50 mm to contact | -330, 470, -297 | -330 / 470 / 28 / R[14] 1 / R[15] 30 | 125, 33, -58, 0, -32, -56 | 32.1 | OK | let go if the cup will hit an edge or the cube moves; the plunger takes up to 35 mm |
| 8 | **vacuum OFF** | - | R[14] = 2 | - | - | touch v2 DRAFT (pretend only until the lines are on the robot) | stop if the cube does not follow |
| 9 | dwell 0.1 s | - | - | - | - | OK | - |
| 10 | place: rise to 60 mm above | -330, 470, -237 | -330 / 470 / 88 / R[14] 0 / R[15] 30 | 125, 27, -50, 0, -40, -56 | 33.3 | OK | if the cube did not come up with the cup (pick) or came up with it (place), stop and re-look |
| 11 | move to (-330, 470, -25) (straight up to 300 mm) | -330, 470, -25 | -330 / 470 / 300 / R[14] 0 / R[15] 30 | 125, 13, -23, 0, -67, -56 | 40.7 | OK | let go of the deadman if the arm heads anywhere but the target |
| 12 | move to (120, 440, -25) (park off the sheet's +X side, wrist at 0) | 120, 440, -25 | 120 / 440 / 300 / R[14] 0 / R[15] 0 | 75, -3, -24, 0, -66, -36 | 65.8 | OK | let go of the deadman if the arm heads anywhere but the target |

## Automatic stops (laptop side, in addition to the pendant)

* readback more than 2.0 mm from a target, or the arm not where the last move left it
* TOUCH answers R[10] = 9 (refused) or does not answer in time
* the laptop pre-check fails from the live position; `runs/realarm/STOP` exists; Ctrl+C
