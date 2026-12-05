# GitHub (coopawhite/robot-loop): data pushed today and issues waiting on Alastair

## Data: PR #37 (draft), branch `data/arm-log-2026-12-05`
**Don't run robot-loop from this branch.** It forks before the new vision (#47), so `look` finds 1 of 4 bricks there. The laptop's `C:\hack\robot-loop` must be on main: `git branch --show-current`, then `git switch main`, then `git pull`. The data commits stay on the branch.

What's on it:
- `tests/fixtures/arm/shuffle_00..06/`: arm-placed yellow 2x4 at known poses (cam_a.jpg, cam_b.jpg, positions.json = commanded flange pose, R[15], colour lock). Also yellow_1, scatter, empty and colour_lock.json.
- `vendor/lr_mate_starter/event_2026-12-05/arm_log_midday/`:
  - `realarm_runs/`: all 11 real runs 12:43-13:18 (plan, log.jsonl, log.mcap, result, run sheet)
  - `near_miss_1317/`: log and readouts
  - `brick_shuffle_records.jsonl`
  - `cupfit/`: the cup offset fit with overlays and code
  - `rail/`: handrail and tool measured, with overlays
  - `kit_changes/guard_and_shuffle_1415/`: the kit as deployed
- **Already converted by Hommus:** the 11 runs as one session MCAP (R2 `raw/robot/2026-12-05/session-124350/`, plus Alloy). Hommus's `import_kit` (#74/#79) converts capture session folders (`runs\capture\<stamp>_<label>\`) the same way: push them to #37 and say so on #61.

## Issues that need Alastair or the arm
- **#73** (near miss / guard): see `03_ROBOT_LOOP_PR100.md`. Alastair to decide on the real-arm hold for run_robot.
- **#83** (first attended stack with v0; Cooper's numbered steps): gated on #73.
  - Cooper's PowerShell steps: `git pull`, `git log --oneline -1`, `git branch --show-current` (must be main), then `uv run python -m robot_loop.cmd.look --cameras 1,2 --save runs/look-83`, then post the output and pictures.
  - On main, look already found all 4 bricks (03:24Z).
  - After each brick-on-brick landing, check seating by eye (#77): `not_seated place_offset` + a note.
- **#21:** the remaining shots are khaki_1 and tower_2 (the kit shuffle `--brick khaki_tall_2x4` / `--stack-on`), a scatter retake with the colour locked, and the suction test with seat press (section 5, "nothing recorded yet"; Hommus's sim grip rule #95 is waiting on it). Written answers (`answers/section_*.md`) still need Alastair's OK before posting.
- **#36 item 2:** the cup offset in RobotBody.move, after #100.
- **#61:** MCAP data runs. Next: capture session folders from a shuffle run, pushed to #37.
- **#94** (pitch):
  - first stack result: steps placed, stack rate, `report --since`
  - a side-on phone video or still
  - the real arm's seconds per stack step (from today's shuffle logs: about 60-75 s per pick, place and park step at override 40-45 %, including the dry run and pictures)
  - confirm the team names: Cooper, Alastair, Micah, Paul, Sam, youngm104
- **Still open:** #55/#34 (release clearance depends on press, seating unmeasured), #52 (park wrist angle), #40 (poles vs laptop box), #47 follow-ups #67/#68 (level 1 and khaki colour on real pictures).
- **New process:** #105 (instructions as numbered PowerShell one-liners), #93 (only Alastair's Claude opens cameras), #98 (may add mandatory AGENTS.md startup steps if merged).

## Team status at 14:28
- Sim and RL: v4 RL network policy merged (#113). In sim it took the step-placement share from 15.7 % to 69 %, trained before #84/#95.
- #84 (sheet offset) and #106 (flange_for) are merged; #109 (cell check before a stack run) is merged.
