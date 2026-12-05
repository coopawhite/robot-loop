# Arm laptop kit (C:\hack\robot_lab): collision guard and safe shuffle, deployed 14:15

A copy is on GitHub, PR #37: `vendor/lr_mate_starter/event_2026-12-05/arm_log_midday/kit_changes/guard_and_shuffle_1415/`.

## Collision guard (`collide/`, `docs\COLLISION.md`)
- **What it checks:** every realarm plan is checked in `realarm/validate.py` (every dry run and real run), again from the LIVE pose before approval, and live between moves. It's ON by default in T1 and AUTO (`realarm/settings.json` "collide"); `--no-guard` turns it off.
- **Wrist turns:** a move that turns the wrist more than 90 deg with any part below 200 mm is refused.
- **Model:** the arm's own links, the suction tool and wrist camera, the held brick (grown 5 mm), the camera poles, the base, and the measured handrail and clamp, all in `collide/config.json`. Static model only by default. Camera World, wrist check and live watch: `"cameras": true`, never run on the real cell.
- **Commands:** `python -m collide check PLAN.json [--start x,y,h,angle] | look | watch | selftest`. Launchers: `COLLIDE_CHECK_PLAN.bat` (newest plan), `COLLIDE_LOOK.bat`, `COLLIDE_WATCH.bat`.
- **realarm/touch.py:** `cup_arrived` = the R[14] of the last move that arrived. After an early stop with the valve on, it prints "Suction is still ON ... CUP_OFF.bat"; nothing is sent automatically.
- **Proof hash:** realarm cfg_hash is unchanged (850fe9adc94c86a2), so existing proofs are valid.
- **Tests:** tests_collide 93 and tests_shuffle 23 pass, 116 together. Run in the cloud copy, **not yet on the laptop**: `.venv\Scripts\python.exe -m pytest -q tests_collide tests_shuffle` (about 8 min; run them alone because they share a motion lock). The older test_realarm / test_servo / test_practice give the same pass/fail as before the change.

## Measured 5 Dec (pole cameras; robot world mm; h above the sheet)
- **Handrail:** a straight tube 31.1 mm across, along X. At X -304: Y 711.2, h 342.4. At X -44: Y 713.2, h 347.7. Underside h ≈ 329, top ≈ 360; ±6 mm in h, ±5 mm in Y. Extended in the model across X -560..210; the ends and supports were not seen.
- **Not measured, so the model is conservative:** a dark flat bar just under the rail (the rail is extended 40 mm down) and a black clamp near X -260 ±40, Y 695 (a box).
- **Tool:** the bar's camera end (marker 48) points to world yaw **-174.2** at R[15]=0 and turns with R[15]. The C920 is about **210 ±20 mm out, 160 ±20 mm below the flange** (the old model said 60 mm). The camera mount itself is not modelled.
- **Brick on the cup:** look centre = flange + b + Rot(R)·c, with R = 39.125 + R[15], b = (-11.5, +0.9) and c = (-2.2, -3.6) (|c| 4.2 mm); rms 1.1 mm. The long axis is at 139.1 + R[15]. Positive R[15] turns anticlockwise. Each placement turns the brick about -0.6 deg on the cup.
- **Margin over the rail:** at cup h 300 with the wrist at -15..-90 and cup Y ≥ 470, the camera clears the rail top by only 0-4 mm. 350 gives ≥ 23 mm, 400 gives ≥ 37 mm. So travel at 350-400 near +Y, or keep the wrist at 0 or more.
- The overlays and fits are on #37: `arm_log_midday/rail/` and `arm_log_midday/cupfit/`.

## Brick shuffle (`tools/brick_shuffle.py`)
- **Launchers:** `SHUFFLE_T1.bat` (N steps, default 11, stops at the first problem), `SHUFFLE_ONE.bat` (one step; also `--at X Y ANGLE`, `--other-at`, `--clear-stopped`), `SHUFFLE_LOOK.bat` (cameras only: find the brick and set the state), `SHUFFLE_STATUS.bat`. `SHUFFLE_ALL.bat` is retired.
- **Moves:** each step does pick -> up -> across at travel height with the target wrist angle -> place -> up -> park (120, 440) with the wrist back to 0 at travel height. Travel height is the lowest of 300/350/400 that `check_plan` passes. A refused target is skipped with the reason: with today's config, targets 7 (-190, 540, -80) and 9 (-100, 470, -45) hit the rail.
- **Each step:** dry run, then `realarm run --real --deadman-start --vacuum none` (live guard on). Pictures come from `issue21/snap.py` (cam A = device 1, B = 2, locked colour from `~\arm_pictures\colour_lock.json`: A 4218 K, B 3992 K, exposure -6, gain 0). Truth goes to `runs\brick_shuffle\records.jsonl`. A capture session records the wrist camera plus the robot pose read-only at 4 Hz (`--no-capture` turns it off). A `runs\realarm\STOP` file stops between steps. After a stop it writes `STOPPED.txt` (reason, whether the cup holds a brick) and never retries.
- **Khaki and tower:** `--brick khaki_tall_2x4` and `--stack-on` give the khaki_1 / tower_2 shots Cooper asked for (#21), with a 3 mm stack press because seating isn't measured yet (#34/#55).
- **State:** k=7. The brick's position is unknown (it isn't in the cup), so run `SHUFFLE_LOOK.bat` first.
- **Not tested on hardware:** the console run, `--look` with real cameras, the capture subprocess, Windows Ctrl+C.

## Other launchers made today
- `CUP_OFF.bat`: a 0 mm move with R[14]=0. Needs TOUCH2 running fresh.
- `PLACE_HERE_T1.bat`: put the held brick down where the arm is, then up and park. Guard-checked.
- `AIR_OFF.bat`: RO[2]/RO[3] off, no motion.
- `ROBOT_READOUT.bat`: read-only; now includes RO states.
- `LIFT_PARK_T1.bat` (`issue21\bat`) and `PARK_CLEAR_T1.bat`. Neither is guard-checked except through realarm's validate, which now runs the guard.

## Other Claude session
New `BUILD_*.bat` / `BUILD_GUIDE.md` appeared in `scripts\` at about 14:09, from another session. Its realarm runs now go through the guard too and may be refused. Point it at `docs\COLLISION.md`.

## Known weak points, worst first
1. Nothing stops a move under way (TOUCH2 has no skip condition); the guard only refuses before a move or ends the run after one.
2. Not modelled: the camera mount, the rail ends and supports, the cart, the compressor, other bricks and towers.
3. The camera scene (when on): white on white, over-reads near the base, shadows count as occupied.
4. 4 Hz pose polling during runs may load the controller's web server (untested).
