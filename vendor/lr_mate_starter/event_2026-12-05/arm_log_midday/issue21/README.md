# Issue #21 at the robot

The launchers are in `C:\hack\robot_lab\issue21\bat\`. **Claude** means the orchestrator (it double-clicks). **Alastair** means the person at the pendant (he jogs, and he presses y, n or a number). Nothing here moves the arm or writes to the controller. It only reads the arm's position from the controller's web page, and only Alastair jogs.

A window that closes by itself has saved the result. A window that stays open has a CHECK or "Not saved" line: Alastair reads it, fixes it, and presses any key. Claude then runs the same launcher again, which replaces the old record. Claude can read `issue21\last.txt` to see what the last window said, and run `SHOW.bat` to list what is still missing.

## Before starting
1. Claude: close anything else that uses the webcams (realcam watch, the servo window, the camera app).
2. Alastair: put the pendant in T1 at low override with tool 1 and frame 0. He holds the deadman for every jog.

## Section 2: the height limit
3. Alastair: jog the cup to about 300 mm above the middle of the sheet.
4. Claude: run `HOVER300.bat`. Alastair presses y or n: does the cup clear both cameras and the light frame?
5. Alastair: jog the arm well clear of the sheet and the cameras.

## Section 3: which camera is which
6. Claude: run `SNAP_ids.bat` three times, a few seconds apart. Then look at `%USERPROFILE%\arm_pictures\ids_dev*.jpg` to check that device 1 is the pole on the +x side (on the right, seen from the robot).

## Section 4
7. Alastair: read `answers\section_4.md` (it is short) and say OK, or say what changed.

## Section 5: the suction test (one yellow brick, then one khaki brick)
8. Claude: run `SUCTION_yellow.bat`. Alastair does each move from the pendant and answers each prompt in the window.
9. Claude: run `SUCTION_khaki.bat` and do the same.

## Section 6: the stack spot and the four free spots
10. For each spot, Alastair jogs the cup tip down to touch the sheet at the spot's centre, turned so that the cup's long side lines up with where the brick's long side will go.
11. Claude then runs that spot's launcher: `SPOT_stack.bat`, `SPOT_free1.bat`, `SPOT_free2.bat`, `SPOT_free3.bat`, `SPOT_free4.bat`. The window warns if the cup is not touching, if the spot is outside the box, or if two bricks would sit less than 40 mm apart.

## Section 7: pictures for perception (the same routine for every shot)
12. Alastair: place the shot's bricks (`config.json` > `shots` lists them).
13. For each brick, Alastair lightly touches the cup to the centre of the brick's top. Claude runs `BRICK_<shot>_<n>.bat`.
14. Alastair: jog the arm clear of the sheet. Claude: run `SNAP_<shot>.bat`.
15. Shot order: `empty`, `yellow_1`, `yellow_2`, `khaki_1`, `khaki_2`, `scatter`, `touching`.
16. Towers, built one brick at a time:
    - **tower_2:** bottom khaki, then `BRICK_tower_2_1`. Next khaki on top, then `BRICK_tower_2_2`. Arm clear, then `SNAP_tower_2`.
    - **tower_3:** `SAME_tower_3` (copies the two covered bricks). Yellow on top, then `BRICK_tower_3_3`. Arm clear, then `SNAP_tower_3`.
    - **tower_4:** `SAME_tower_4`. Yellow on top, then `BRICK_tower_4_4`. Arm clear, then `SNAP_tower_4`.

## Afterwards
17. Claude: run `BUILD_ANSWERS.bat` (every launcher also does this quietly). Then read `answers\section_*.md` and `answers\positions.json` and show them to Alastair. **Nothing is posted until he says OK.**

## Notes
- Tests: from `C:\hack\robot_lab`, run `.venv\Scripts\python.exe -m pytest -q issue21\tests`. Without pytest, run `.venv\Scripts\python.exe issue21\tests\test_issue21.py`.
- If you change the cameras, focus or shots in `config.json`, run `.venv\Scripts\python.exe issue21\make_bats.py` to rewrite the launchers.
- Focus is 0 (the kit's setting), not the 20 in the issue: see `answers\section_3.md`.
- The `touching` shot uses one yellow brick and one khaki brick. The issue does not say which bricks to use, so this was our choice.
