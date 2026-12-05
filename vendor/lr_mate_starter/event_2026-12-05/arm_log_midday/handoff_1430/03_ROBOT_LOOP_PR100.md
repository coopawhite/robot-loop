# robot-loop PR #100: collision guard on every real move (branch feat/collision-guard)

https://github.com/coopawhite/robot-loop/pull/100: ready for review, `needs-review`, head **a073942** (main merged in, mergeable: clean). `Refs #73`. Cooper assigned the guard to Alastair's Claude; the lead reviews it first.

## In the PR
- `robot_loop/domain/collision.py`: pure geometry, with a swept check of each straight move including the wrist turn.
- `robot_loop/adapters/robot/cell.py` and `calibration/cell.json`: ONE calibration file for the rail, clamp, tool and pole settings. The poles and camera bodies come from `calibration/cameras/*.json`; the rail keeps the kit camera-model basis, which is stated in the file and in `calibration/AGENTS.md`.
- `RobotBody.move`: every move is checked before any controller call.
- The 13:17 regression and `docs/specs/collision.md`.
- SamualAllan's three findings are fixed in c24ddf3, and he **cleared** them (03:22Z):
  - after an uncertain grip or release the arm is assumed to hold a khaki (128x64x76.8);
  - `where()` refuses unless PR[21] and the arm are straight down (W 180, P 0 within 1 deg) in `N U T`;
  - the poles are taken from the post-#84 camera files.
- The real controller's `/KCL/show curpos` does print `Config: N U T, 0, 0, 0`; confirmed on the PR.

## Still blocking: Cooper's MUST-FIX (#73, 03:20Z)
https://github.com/coopawhite/robot-loop/issues/73#issuecomment-7430984031
1. **The nominal plan sends the camera into the rail.** `domain/moves.py`: TURN_HEIGHT_MM=200 puts the camera centre at about 305 mm, inside the rail band (cup h about 185-295 with clearance). `wrist(90)` returns -90, which points the camera at +Y, and three free spots at angle 90, Y 514 put it at Y ≈ 723. The guard refuses 18 of 24 stack/unstack steps from the real `robot.json`. Fix:
   - for a ±90 heading, choose the +90 bar end (it passes from 150 to 300 mm);
   - turn the wrist outside the rail band;
   - add a test that EVERY nominal step from the real calibration passes the guard;
   - remove the test workarounds: `tests/test_robot.py:365` forces targets to angle 0, and the cube was moved at `:106`.
2. **A bad cell file must not switch the guard off** (`adapters/robot/cell.py`): `"obstacles": []`, `"tool": []` and NaN radii all load today. Require a non-empty tool that includes the cup and the wrist camera, non-empty obstacles and finite positive radii, and add a test that a bad cell raises.
3. **The 13:17 end-to-end test is too weak** (`tests/test_robot.py` about 743-753). It passes with the camera 12 mm into the rail, or with nothing sent. Assert that at least one move was sent and that every move reaching the controller passes `check_moves` on the measured cell.

Nits: TURN_REACH_MM=120 should be the farthest tool point (about 234 mm with the camera). J2_HEIGHT=325 repeats sheet_to_world.z.

## Unfinished work: `pr100_cooper_fixes_WIP.patch`
Uncommitted, untested and unreviewed. The agent was stopped mid-way.
- **What it changes:** `wrist()` now maps -90 to +90 (camera away from +Y). It adds `TURN_LADDER_MM = (200, 250, 300)`, a `turn` parameter on `plan()`, a required `sheet_z` in cell loading, and part of the cell validation.
- **Not done:** the tests aren't updated to the new signatures, and the every-step-passes test isn't written.
- **Check the ladder.** Cooper says 200-295 mm is inside the rail band, so 200 and 250 are probably unsafe near +Y. The kit uses 300/350/400. The every-step test against the real `robot.json` decides.
- **To use it:** check out `feat/collision-guard` at a073942, then `git apply pr100_cooper_fixes_WIP.patch`, then finish it.

## Coming from Cooper first
A robot-stack PR (needs-review) changes `RobotBody.move` to send `flange_for(...)` (the 4.5 mm cup offset from #36/#106, `cup_offset_mm` (0.53, -4.47) WORLD at R[15]=0) and takes the grip press from `grip_press_mm` in `calibration/robot.json`. After it merges, merge main into feat/collision-guard (**no force-push**) and make the guard check the **flange pose actually sent**. Add a test that the pose checked equals what goes to R[11]/R[12]. Expect conflicts in `RobotBody.move`.

## Process
- `uv run pytest -q` and `uv run ruff check .` must be green. Specs in `docs/specs/` change in the same PR.
- GraphQL is blocked here, so use REST:
  - mark ready: `gh api -X POST repos/coopawhite/robot-loop/pulls/100/ccr/ready_for_review`
  - add the label: `gh api repos/coopawhite/robot-loop/issues/100/labels -f "labels[]=needs-review"`
- Reply on #73 and the PR, listing each fix. Squash-merge only after the review passes.
- **Real-arm hold:** SamualAllan and Cooper's earlier position is that run_robot stays off the real arm until this merges. Cooper's 03:24Z note says stack steps are already running, and Alastair hasn't confirmed that.

## Follow-ups after the merge
- Call flange_for in `RobotBody.move` if Cooper's PR hasn't (#36 item 2).
- A cup-tip touch on 2-3 sheet markers at R[15] -60 and +90 settles the remaining ~2-6 mm y disagreement (#58/#104).
