# Fresh-eyes review: buildloop + brickplan.py changes (5 Dec, about 13:40)

Reviewer: a separate agent, not the author. Nothing in the kit was changed. The scripts I used to show the problems are in `/tmp/rv/`.
**Note:** other agents were still editing while I reviewed. `loop.py`, `__main__.py`, `doctor.py`, `evaluate.py` and `memory.py` changed at 13:32-13:33, `scene.py` at 13:33 and `colour.py` at 13:34, and the `scripts/BUILD_*.bat` files arrived at 13:30. I re-read the changed parts. The line numbers below are from the 13:35 versions.

## Summary

The basic path to the arm is sound. `KitHands.execute` writes one plan file, dry-runs that same file and only then runs `realarm run --real --deadman-start` on the same path. realarm's proof gate hashes the plan file's bytes and the config, so any change after the dry run is refused. No other buildloop code builds a `--real` command, and the voice input never counts as a yes.

The problems are in the loop's logic around that path:

| # | Rank | Problem |
|---|---|---|
| B1 | BLOCKER | A real run the operator stopped is treated as "refused", and the loop starts more real runs |
| B2 | BLOCKER | Practice and evaluate keep starting real runs after a failure or a doctor "stop" |
| B3 | BLOCKER | The move from the park spot to the first pick sweeps through tall structures (confirmed in the team's own pretend cell) |

There are also several SHOULDs about heights, memory and the judge.

---

## BLOCKERS

### B1. A stopped REAL run counts as "refused", so the loop retries with more real runs
- **Where:** `buildloop/execute.py:133-134` returns the real run's exit code. `realarm/__main__.py:133` returns **2** for a real run that stopped: deadman let go, readback mismatch or STOP in the middle of a run. `buildloop/loop.py:686` and `:919` then say `"refused" if ... ex.exit_code == 2 else "move_failed"`. A failed DRY run also returns 2, so the two cases look the same. `doctor.after_step` handles "refused" with a re-look and a park (another real run), then a retry (another real run). `loop.park()` (`loop.py:147-152`) only notes a failed park and carries on, including the park right after the yes (`loop.py:1079`).
- **What goes wrong:** Alastair lets go of the deadman because a brick is about to be hit. The loop runs a park (a new dry run, 5 s countdown and real run), looks, then re-runs the same placement. It does that before the doctor finally stops it. A gate refusal (exit 3) is handled correctly as `move_failed`, but a genuine stop is not.
- **How I showed it:** `/tmp/rv/real_stop.py` uses a fake runner where every dry run passes and every REAL run exits 2. `run_build("tower 2 high")` still starts **5** real runs: park, attempt 1, park, attempt 2 and the end park. The first park was itself stopped, and the build went on anyway. `scripts/BUILD_T1.bat` tells Alastair "the build stops when a brick's run is stopped", which the code does not do.
- **Fix:** in `KitHands.execute`, mode real, rc != 0 → return a marked result, for example `ExecResult(False, rc, "REAL run stopped ...")` with a `real=True` flag or a fixed reason prefix. The loop must then turn any failed real run, including a failed park, into `move_failed`. That means stopping the session, with no park, no re-look and no retry. A failed park at the start or after the yes must also end the session. Add a test with the fake runner above.

### B2. Practice and evaluate keep sending real runs after failures
- **Where:**
  - `loop.py:1234-1240` (`run_practice`): practice only stops on `move_failed` (which B1 never produces) or on a reason containing "in a row". `hist` starts again for each task inside `build_blueprint`, and practice uses `max_attempts_per_step=2`. So a task stops on "used all 2 attempts" or "refused twice", and practice goes straight on to the next task.
  - `loop.py:1305-1322` (`evaluate_session`): the reset `take_off` result is not checked. The next test run starts even if the reset failed. It only breaks on `move_failed`.
- **What goes wrong:** with every real run stopped, `run_practice(n=3)` started **10** real runs (also `/tmp/rv/real_stop.py practice`). The run ended with `"ok": True`-style output and never said "Practice stopped". `BUILD_PRACTICE_T1.bat` promises "It stops by itself after 3 failures in a row or if a run is stopped", which is false.
- **Fix:** in real mode, any failed real run or any doctor "stop" (`res["stopped"]`) should end practice and evaluate, at least in real mode. Count failures in a row across tasks, not per task. In evaluate, stop if a reset take-off fails.

### B3. The move from park to the first pick, and the park move itself, can sweep through tall structures
- **Where:**
  - `realarm/brickplan.py:480-509` (`steps()`) and `:732-761` (`park_steps` / `add_park`): every buildloop plan now ends parked at (120, 440, 300 mm). The next plan's first move is a straight diagonal from the park spot down to the first pick hover, which is at travel height `th`. That height only covers bricks near the pick→place path (`path_need`), not the path from the park spot. The dry-run simulator starts from its own home pose, and the live pre-check only checks reach and the box, so neither sees this move.
  - The park itself also has problems:
    - It stays at a fixed 300 mm, even when `th > 300`, so it moves *down* over the brick just placed.
    - It never checks that 300 mm clears the tallest top (structures allow tops up to about 413 mm).
    - `plan_park()` with no `from_xy` moves diagonally from wherever the arm is, for example after a stop in the middle of a run, to the sheet centre at 300 mm.
- **What goes wrong:** a 4-brick tower (top 230.4 mm) stands at PR[21], and buildloop clears a loose D2 on the far side ("clear the site", repair, undo or an evaluate reset). The straight line from park to the pick hover crosses the tower footprint at a cup height of 147 mm, about 90 mm below the stud tops (`/tmp/rv/park_path.py`). Running that exact plan in `buildloop.simworld.SimCell` from the park spot gives the following (`/tmp/rv/park_sim.py`):
  `knocked t2, knocked t3, knocked t1 (63 mm)`
- **Fix, all in brickplan, small and testable:**
  - With `park=True`, put a move at `max(PARK_H, th)` over the first pick XY at the *start* of the plan, so the cup crosses at park height and then comes straight down.
  - Make the park height `max(PARK_H, th, tallest top + stud + clearance)`, never lower than the last move. That is the team's rule in `docs/specs/stacking.md`.
  - The first park of a session should go straight up from the live XY. Until it can, keep using `PARK_CLEAR_T1.bat` by hand and never auto-park after a stopped run (see B1).

---

## SHOULD

1. **Nothing keeps plans away from the camera poles.**
   - Where: `realarm/validate.py`, `brickplan`, and `loop.py:434` and `:558`.
   - From `realcam/poses.json` and `sheet2robot.json`, camera A is at robot XY (45, 726) and camera B at (-421, 720), both inside the TOUCH2 box (Y up to 745). There is no keep-out anywhere.
   - `choose_brick` will pick any brick within 20 mm of the box edge (Y up to 725). The plate fallback in `take_off` puts bricks up to Y 650, and a D2 carried at yaw 90 then reaches about Y 714.
   - Memory corrections are capped (10 mm, plus at most 5 mm "follow"), so a correction alone cannot reach a pole. The risk comes from what is picked and where bricks are put.
   - Fix: measure the pole bases and add keep-out circles to `config/hackathon_cell.json`, checked in `brickplan.finish`. Until then, limit buildloop picks and places to Y ≤ about 620.
2. **Memory caps are not applied to values loaded from file.**
   - Where: `memory.py:108` returns a stored key without capping, and `pick()` (`:130`) does the same. `press` is never capped on load either.
   - `brickplan.transfer` (`:439-440`) accepts any `press` or `pick_press`. The only limit is R[13] ≥ 0, so a press of 40 mm would bottom out the 35 mm plunger.
   - Fix: clamp on load. Add hard limits in brickplan as well (press ≤ 15 + 6, aim ≤ 15 mm, pick_aim ≤ 10 mm), because brickplan is the safety layer.
3. **Dry mode learns into the REAL memory.**
   - Where: `__main__.py:141` uses `Memory()` for dry mode, and the loop learns from `_predict` scenes.
   - With "follow", the predicted error is `-follow`, which is a made-up measurement. Every dry session also adds a new memory version.
   - Fix: `learn=False` in dry mode, or a separate `memory_dry.json`. Also `Ctx` falls back to `Memory()` (the real file) when mode is "sim" and no memory is passed (`loop.py:68`). Default it to `memory_sim.json`.
4. **Learnt aim plus `--servo` corrects twice.** Memory learnt without the servo already adds the opposite of the arm's error. With `--servo` the cup goes exactly to the aimed XY, so the brick lands at target + aim. Fix: keep memory per servo mode (a key suffix), or set aim to 0 when `--servo` is on.
5. **The judge is stricter than the team and pushes when it should re-place.**
   - Where: `evaluate.py:24-26` and `:243`.
   - `PLACED_TOP` is 3 mm, but the team uses 5 mm, and their spec only promises a camera top within 5 mm. Expect false `not_seated` results: an empty-cup push on a seated brick, then "pick it up and place it again" off the tower.
   - `not_seated` is decided before the XY check, for anything up to 20 mm off, so a brick 15 mm off the grid and resting on studs gets *pushed* at its centre and can tip.
   - Fix: `PLACED_TOP = 5`. Only re-seat when `exy ≤ 5` (the studs self-align) and `etop` is between 2 and 9 mm. Otherwise call it misplaced.
6. **The re-seat push depth ignores the learnt press.**
   - Where: `brickplan.py:775` uses `w.press` (15). The place used `15 + memory press`, and `loop.py:754` gives `push = min(6, 3 + press)`.
   - When the press is 3 or more, the "push" is no deeper than the place it follows.
   - It is bounded: at most 21 mm into a 35 mm plunger, so it is safe but useless. Base it on the place press used, with a total cap of about 25 mm.
7. **Colour→kind trust.**
   - Where: `realcam/bricks.json` `colours_buildloop`.
   - Yellow is still a guess (H 21-34) and khaki's band ends at H20, so the two bands sit right next to each other. The table ties yellow to D2 only.
   - If a khaki D7 is classed yellow, it is fitted as a D2: top 38.4 mm planned, 76.8 mm real. The pick would then drive the cup about 53 mm into its top, past the 35 mm plunger.
   - Fix: teach yellow on both cameras before real runs. Refuse a pick when the two cameras disagree on kind or top, or when the measured top doesn't match the kind's H.
8. **Docs out of date in the new .bat files.**
   - `BUILD_T1.bat` says it parks *first*, but in real mode the code now looks first and only parks after the yes.
   - `BUILD_PRACTICE_T1.bat` and `BUILD_EVALUATE_T1.bat` say "There is NO typed yes", but the CLI now asks for one (`real_yes`).
   - `BUILD_T1.bat` and `BUILD_PRACTICE_T1.bat` promise stop-on-stop behaviour that the code does not have (B1, B2).

## NIT

- `world_from_scene` (`loop.py:395`) builds the World with `z_ref = PR[21]` but brick bases above the *sheet* (`top - up - H`). That puts every height `up` lower than planned, about 0.4 mm today. Pass `z_ref = pr21_z + up`.
- In sim and dry modes the voice yes (`__main__.py` `by_voice`) matches by substring. "don't do it" matches "do it", and "look" matches "ok". No motion follows, but it is wrong.
- In `memory.place()` the fallback to the pick correction has the opposite meaning: a pick offset −e should give a place correction of +e. Nothing calls it today (`learn_pick` is never used).
- `KitHands._env` does not set `PYTHONUTF8`. Without the .bat files, a child process's cp1252 output decoded as UTF-8 becomes U+FFFD, which then can't be printed on a cp1252 console. Today realarm only prints ASCII and every .bat sets `PYTHONUTF8=1`, so nothing breaks yet.
- If two buildloop processes share one `--session` name, they write the same `plans/001_*.json`. The proof gate and the motion lock still keep this safe.
- The carry clearance is 10 mm over the studs. The team uses 25 mm over the tops, which is about 18 mm over the studs.
- `tests/test_buildloop_e2e.py::test_pixels_mode_tower_of_3_above_160_mm` now **XPASSes** (after the scene.py change at 13:33). Remove its xfail mark so it protects against the bug coming back.

---

## Tests

| File | Now (each file run alone) | Baseline (12:50 brickplan) |
|---|---|---|
| test_buildloop_language | 84 passed | n/a |
| test_buildloop_perception | 20 passed | n/a |
| test_buildloop_core (13:33 version) | 26 passed | n/a |
| test_buildloop_e2e | 20 passed, 1 xpassed | n/a |
| test_bricks | 2 failed (height-limit ×2, already known) | the same 2 failed |
| test_realarm | 3 failed: `test_refusals`, `test_touch2_listing_pretend_and_readback_gate`, `test_rehearsal_end_to_end_fast` | the same 3 failed |
| test_practice | 8 passed | 8 passed |
| test_servo | 11 passed | 11 passed |

**No new failures compared with the baseline.** One run of test_realarm also failed `test_batch_needs_its_own_proof...` with `FileExistsError runs/realarm/MOTION.lock`. Another agent was running tests in the same kit at the same time, and the test passes when run again.

**All files in one pytest command (the brief's command):** collection fails with `ERROR tests/test_practice.py - TypeError: 'NoneType' object is not subscriptable`, so nothing runs.

**Why `test_teach_cli_one_colour_on_the_sheet` fails in a full run:** several test modules set `os.environ["REALCAM_DIR"]` *when they are imported*: `test_buildloop_perception.py:24`, `test_bricks.py:23`, `test_servo.py:35`, `test_practice` and others. pytest imports every module before running any test, so the last module imported wins. In the full run that is test_servo's temporary folder, which has no `sheet2robot.json`. `colour.teach_cli` then answers "no realcam/sheet2robot.json" with rc 2. The same leak makes test_practice's import-time `_s2r()` fail when it is collected after test_bricks.
- I reproduced it with `pytest tests/test_buildloop_language.py ... tests/test_servo.py -k teach_cli`, which fails, while the perception file alone passes.
- Fix: set REALCAM_DIR per module or per test, with a fixture using `monkeypatch.setenv`, or pass the folder to `teach_cli` explicitly. Don't set it at import time.

## For memory

- The pole cameras in robot XY, computed from `realcam/poses.json` and `sheet2robot.json`: A is at (45, 726), 783 mm above the sheet; B is at (-421, 720), 798 mm up. Both are inside the TOUCH2 box.
