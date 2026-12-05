# Run sheet: park clear of the sheet (for pictures)

Made 2026-12-05 12:43 | plan 59faeb4a724b1385 | settings 850fe9adc94c86a2 | profile **touch** | layout **legacy_photo** | TOUCH v2 DRAFT (R[14] cup, R[15] angle)

**Validation: PASSES every laptop check.** 2 moves, about 11 s at the plan speeds (the real arm runs at TOUCH's own speed x the pendant override).
**Pretend controller dry run:** OK (2/2 steps, worst readback 0.0 mm) - all steps done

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
| 1 | move to (-189, 474, -25) (straight up to 300 mm above the sheet centre) | -189, 474, -25 | -190 / 474 / 300 / R[14] 0 / R[15] 0 | 112, 4, -24, 0, -66, -73 | 37.6 | OK | let go of the deadman if the arm heads anywhere but the target |
| 2 | move to (120, 440, -25) (across to the park spot off the +X side of the sheet, 300 mm up (clear of both cameras' view of the sheet)) | 120, 440, -25 | 120 / 440 / 300 / R[14] 0 / R[15] 0 | 75, -3, -24, 0, -66, -36 | 65.8 | OK | let go of the deadman if the arm heads anywhere but the target |

## Automatic stops (laptop side, in addition to the pendant)

* readback more than 2.0 mm from a target, or the arm not where the last move left it
* TOUCH answers R[10] = 9 (refused) or does not answer in time
* the laptop pre-check fails from the live position; `runs/realarm/STOP` exists; Ctrl+C
