# Mock challenges: rehearse the whole hackathon before it starts, then swap the challenge on the day

Alloy Robotics x OpenAI Physical AI Hackathon, Sydney, Saturday 5 December 2026 (doors 9:00, brief 10:00,
submissions close 18:30, simulation-only entries judged the same as hardware, teams up to 6, judges from OpenAI,
Cloudflare and Alloy). Built Friday 4 December. **Simulator only: nothing in `challenge/` commands a real robot.**

The real brief is secret until 10:00. This package lets the team run a complete challenge now (spec, plan,
simulate on both robots, score, diagnose, report, hand-off files) so that at 10:00 the only job is to write the
real challenge as a spec (or type it in words) and press go.

## What the organisers will probably set (ranked)

Evidence: the event page says the challenge "centres on the learning loop (run, capture, find the failure, fix,
run again)" and the theme is helping "robots learn from their runs and fail less"; Alloy's product is AI agents
that find the causes of robot failures in logs, telemetry and video, with an MCP server for Codex / Claude Code;
the organisers' Antioch account (docs/ANTIOCH_RECON_2026-12-04.md, docs/antioch_runs/README.md) holds an SO-101,
red / green / blue cubes of 25 / 40 / 55 mm, a 600 x 500 mm workcell, and `so101_authored_motion` runs: one
motion replayed in 32 environments with the cube jittered 12 mm, scored as "placed" with a seated gap;
`so101_real_replay` fits a sim motor model to the real arm; `so101_live_teleop` streams a leader arm. LeRobot
hackathons start with "pick a small object and drop it in a bin" and then go free-form.

| rank | spec | what | why we think so |
|---|---|---|---|
| 1 | `fail_less_pad` | pick-and-place onto the pad in 32 jittered envs, with a hidden problem; find it from telemetry, fix it, run again, show it fails less (paired test) | the brief's own words; Alloy's product; their `kit_fail_less`-style before/after |
| 2 | `pad_place` | the base task: one cube onto the 70 mm pad, 32 envs, 12 mm jitter, success rate | exactly their `so101_authored_motion` runs |
| 3 | `failure_diagnosis` | half the envs carry a hidden fault (calibration offset, weak grip, noisy camera); success rate plus points for naming each failure's cause from the logs | Alloy = "why did this mission fail" |
| 4 | `sort_colours` | red / green / blue into three zones | the cube set has three colours and sizes |
| 5 | `stack_two` | red on green | classic LeRobot task; in SO-101 reach |
| 6 | `spoken_order` | a two-step order given in words, parsed and run | OpenAI sponsor; language to action |
| 7 | `tower_three` | blue, green, red tower | stretch; the SO-101 cannot point down that high |
| - | `surprise_<seed>` | a random new one | rehearse changing the challenge in minutes |

## Quick start

    python -m challenge list                                      the specs, most likely first
    python -m challenge run pad_place --robot both --workers 2    simulate on the SO-101 and the LR Mate, score, report
    python -m challenge run fail_less_pad --robot so101           the learning loop: run, diagnose, fix, run again
    python -m challenge run pad_place --robot lrmate --cup 42 --cube-set large   the LR Mate's other setup (default: --cup 20 --cube-set original)
    python -m challenge run pad_place --robot so101 --backend antioch-payload   payload files for cloud/ and Antioch
    python -m challenge run pad_place --robot lrmate --backend realarm-plan     plan.json for realarm/ (never sent)
    python -m challenge new "put the blue cube in the right zone then the red cube on the pad, 16 environments" --run
    python -m challenge surprise --run --robot both              a random challenge, written and run
    python -m challenge all --workers 2                           every spec on both robots, then the scoreboard
    python -m challenge board                                     re-make runs/challenge/index.html

Windows: `scripts\challenge_list.bat`, `challenge_run.bat pad_place [so101|lrmate|both]`, `challenge_all.bat`,
`challenge_new.bat "the brief in words"`, `challenge_surprise.bat`, `challenge_outputs.bat pad_place`,
`challenge_board.bat`. Tests: `python tests/test_challenge.py` (16 tests, about 30 s).

Each run writes `runs/challenge/<spec>__<robot>__<backend>__<time>/`: `results.json` (everything, per env),
`report.md`, `report.html`, `outcomes.png`, `placement.png`, `success.png`, `end_top.png` (top camera, env 0),
`envs.mcap` (each env record as JSON on `/challenge/run1` and `/challenge/run2`, for Foxglove; needs the `mcap`
package). The scoreboard `runs/challenge/index.html` lists the latest run of every spec x robot x backend with
links; open it straight from disk. Rerun (.rrd) is not written: the rerun package is not in our kit.

## On the day (10:00 to 10:30)

1. Read the brief. Write it as a spec: copy the nearest file in `config/challenges/`, change the goal, objects,
   zones, jitter, number of envs, time limit and scoring; or `python -m challenge new "<the brief>"` and edit what
   it wrote (`--llm` asks OpenAI as well if `OPENAI_API_KEY` is set in the window; the key is never saved).
2. `python -m challenge show <id>` and check the moves it compiled.
3. `python -m challenge run <id> --robot both --workers 2`, open the scoreboard, read the failures.
4. SO-101 / Antioch: `--backend antioch-payload`, then the commands in `antioch_commands.txt`.
5. LR Mate: `--backend realarm-plan --layout-json seen.json` with the camera's layout, then hand `plan.json` to
   the real-arm runbook (realarm/ checks every move and asks the operator before anything moves).

## The spec format (config/challenges/*.json, schema `robot_lab.challenge` v1)

Units mm, kg, s, degrees. Frame: the TABLE frame, origin at the centre of the 600 x 500 mm table top, x along the
600 mm side, y along the 500 mm side, z up; the SO-101 mount is at (0, -180) mm facing +y (the organisers'
RobotMount at (0, -0.18, 0.42) m in their workcell frame = ours + 420 mm in z). The LR Mate sim puts the same table
in its work area (`lab/hackathon.py`, table centre at world (-200, 440) mm), so one spec runs on both robots.
Everything has a default (`challenge/spec.py`), so a spec can be a few lines.

| key | meaning |
|---|---|
| `id`, `title`, `brief`, `likelihood` | names; likelihood ranks the scoreboard |
| `robot` | `so101`, `lrmate` or `either` |
| `objects` | `[{"id": "red_cube", "colour": "red", "size_mm": 25, "mass_kg": 0.0094}, ...]`; default the organisers' three cubes; one cube per colour |
| `fixtures.pad` | `{"size_mm": [70, 70, 4], "pos_mm": "random" or [x, y]}` |
| `fixtures.zones` | `{"left": {"centre_mm": [x, y], "half_mm": [hx, hy]}, ...}`; default left / right / front / back / centre (config/so101_cell.json) |
| `start` | `layout` random or fixed (`positions_mm`), `layout_seeds` (env i uses seed i mod n), `jitter_mm`, `jitter_shape` square / disc, `jitter_which` picked / all, `near_robot` (parts drawn 140 to 175 mm from the SO-101 shoulder, for stacking), `region` so101_ring (default) / table |
| `goal` | `place_on_target` {objects, target pad} (env i moves objects[i mod n]); `sort_into_zones` {assign}; `stack` {order, bottom first}; `sequence` {moves: [{part, to: "pad" / "zone:left" / "on:green_cube"}]}; `instruction` {text} |
| `time_limit_s` | an env slower than this fails (timeout) and earns no time points |
| `perception` | `blind` (acts on the nominal layout: the organisers' replay of one authored motion), `camera` (truth + 2 mm camera error), `perfect` |
| `scoring` | per env: success 100, partial 40 x placed/moves, precision 20 (full at 5 mm mean error, none at 35), time 20 x (1 - t/limit), retry -5 per extra grasp, recovery +10; per run: diagnosis 50 x share of failed envs with the right cause family, improvement 100 x (run-2 rate - run-1 rate); pass at 90 %; `seated_gap_mm` 5, `pad_pushed_mm` 10 |
| `judged` | `where` sim / real / both, `envs` (32 like the organisers), `jitter_seed` |
| `twist` | `none`; `faults` (each env gets one of `faults` with probability `fault_rate`: `tool_offset` {dx_mm, dy_mm}, `camera_noise` {sigma_mm}, `weak_grip`, `heavy_object` {mass_scale}); `learning_loop` (every env gets `faults[0]`; diagnose, fix, run 2 on the same envs) |
| `robot_options` | `lrmate`: `cup_mm` (20), `cube_set` (original), `perception` override (camera: the LR Mate cell looks); `so101`: `motor` (organisers), `friction` |

Success per move (both robots, `challenge/runners.py check_moves`): pad / zone: the part's centre inside the
target's footprint; stack: centre within half the base's width less 2 mm; resting within `seated_gap_mm`; upright;
let go; the pad not pushed more than `pad_pushed_mm`. The env succeeds if every move did and it finished inside
the time limit. Rates come with a 95 % Wilson interval; before / after with an exact McNemar test on the same envs.

## Diagnosis and the learning loop (`challenge/diagnose.py`)

It reads only what a real cell could log: each env's failure reason, the gripper rise, and the PICK ERROR (where
the robot believed the part was minus where a re-look or the gripper contact found it). Rules: a pick error with a
significant mean (t-test p < 0.01, over 1.5 mm) is a calibration offset (fix: subtract it); a failed env whose own
aim was more than the start jitter explains is noisy perception (fix: look before each pick, average 4 looks); one
whose aim was within the jitter's reach is open loop (fix: look before picking); one that was well aimed and still
lost the part is the gripper (fix: carry at half speed, check the grip / vacuum). The injected fault is only used
afterwards to mark the diagnosis. Fixes are applied to the same envs (same seeds) and compared.

## Hand-off files

### Antioch payload (SO-101)
`--backend antioch-payload` runs env 0 once on the nominal layout in our SO-101 sim, exports the commanded joints
with `so101.export_trajectory`, drops the centring squeeze from the events (grasp then release without a lift),
converts and validates with `cloud/payload.py`, and writes `trajectory.json`, `payload.json`, `payload.b64` and
`antioch_commands.txt` (our `kit_authored_motion` / `kit_fail_less` scenarios with `payload_file=`, and the
organisers' `so101_authored_motion` with the base64 text). The authored-motion scorer judges one source -> target;
multi-move goals carry the whole motion and name the first move. It also scores the payload on cloud's local
stand-in engine: that engine's grasp rule (gripper frame within 0.35 x size of the cube centre) does not match how
`so101/` grips (fixed jaw against the cube's side), so it reports these motions as missed; ignore that number.

### Real-arm plan (`challenge/plan_schema.json`, read by `realarm/`)

    {"schema": "robot_lab.challenge_plan", "version": 1, "name": "pad_place (lrmate)", "source": "challenge",
     "challenge_id": "pad_place", "robot": "lrmate", "frame": "...", "units": "...", "layout_seed": 1,
     "steps": [
       {"op": "check", "expect": {"holding": false}, "note": "start: arm at home, vacuum off"},
       {"op": "move",  "xyz_mm": [x, y, z], "yaw_deg": 0, "speed_pct": 10, "part": "red_cube", "note": "above red_cube: camera re-look"},
       {"op": "pick",  "xyz_mm": [x, y, z], "yaw_deg": 0, "speed_pct": 10, "part": "red_cube", "note": "top face centre, 3 mm press"},
       {"op": "check", "expect": {"holding": true}},
       {"op": "move",  "xyz_mm": [...], ...},
       {"op": "place", "xyz_mm": [x, y, z], ...},
       {"op": "check", "expect": {"holding": false}},
       {"op": "wait",  "seconds": 0.5}],
     "checks": [{"part": "red_cube", "target": "the pad", "target_xy_mm": [x, y], "within_mm": 35, "seated_gap_mm": 5}],
     "scene": {"parts": [{"name": "red_cube", "colour": "red", "size": [25, 25, 25], "pos": [x, y], "yaw": 0, "mass": 0.0094}]}}

`op`: move (straight line of the cup tip to `xyz_mm`), pick (`xyz_mm` = cup contact point on the top face: hover,
descend, vacuum on, dwell, rise), place (`xyz_mm` = release point: hover, descend, vacuum off, rise), wait
(`seconds`), check (`expect.holding`; optional `xyz_mm`). Coordinates: the cup tip in the LR Mate world frame
(the frame lab/ and realarm/ use), orientation (W, P, R) = (180, 0, yaw); for robot so101 the table frame.
For the LR Mate the plan is made to fit the real arm's TOUCH program (`challenge/backends.py touch_limits`):
every hover, carry and park height is capped at `lab.precheck.TargetCheck(cfg, "touch").z_cap()` (R[13], an
estimate of 150 mm above the plate); the nominal layout is redrawn (seed, seed + 1000, ...) until every cube, the
pad and the target zones lie inside TOUCH's box (x -430..60, y 250..680 mm world, 10 mm margin); yaw is always 0
(TOUCH keeps PR[21]'s orientation and ignores it). The plan carries a `real_arm` block: `ok`, `sim_only` with
`sim_only_reason` ("sim only on the real arm until R[13]'s limit is raised", when carrying a cube over the
tallest standing part needs more than the cap, e.g. a tower of the large 60 / 75 / 90 mm cubes),
`needs_layout_change` with `out_of_box` (only with a camera layout that does not fit), the cap and the carry need.
The CLI prints these. Checked: `python -m realarm rehearse --from-challenge pad_place` and `... tower_three`
both say READY without `--clamp-travel` (organisers' cubes: the tower needs 130 mm of carry height). Speeds are 10 % of T1;
realarm/ caps them again. The plan is made from the NOMINAL layout: on the day re-make it from the camera's layout
with `--layout-json seen.json` (`{"parts": {"red_cube": [x, y]}, "pad": [x, y]}`, table frame, mm). Nothing here
sends it anywhere.

## Results (simulator, 4 December, see the scoreboard)

| rank | spec | robot | setup | envs | run 1 success (95% CI) | failures | after fix | diagnosis | score % |
|---|---|---|---|---|---|---|---|---|---|
| 1 | fail_less_pad | lrmate | cup20-original | 32 | 8/32 = 25% (13%-42%) | 22 missed, 2 dropped_in_transfer | 25/32 (McNemar p 1.5e-05) | tool_offset (family right 24/24) | 78.3 |
| 1 | fail_less_pad | lrmate | cup42-large | 32 | 15/32 = 47% (31%-64%) | 12 missed, 5 dropped_in_transfer | 30/32 (McNemar p 6.1e-05) | tool_offset (family right 17/17) | 93.7 |
| 1 | fail_less_pad | so101 | organisers-cubes | 32 | 29/32 = 91% (76%-97%) | 2 missed, 1 dropped_in_transfer | 31/32 (McNemar p 0.62) | tool_offset (family right 3/3) | 93.6 |
| 2 | pad_place | lrmate | cup20-original | 32 | 24/32 = 75% (58%-87%) | 6 missed, 2 dropped_in_transfer |  |  | 75.2 |
| 2 | pad_place | lrmate | cup42-large | 32 | 30/32 = 94% (80%-98%) | 2 dropped_in_transfer |  |  | 93.7 |
| 2 | pad_place | so101 | organisers-cubes | 32 | 32/32 = 100% (89%-100%) | - |  |  | 96.7 |
| 3 | failure_diagnosis | lrmate | cup20-original | 32 | 21/32 = 66% (48%-80%) | 9 missed, 2 dropped_in_transfer |  | camera_noise (family right 10/11) | 65.8 |
| 3 | failure_diagnosis | lrmate | cup42-large | 32 | 25/32 = 78% (61%-89%) | 5 missed, 2 dropped_in_transfer |  | camera_noise (family right 6/7) | 78.1 |
| 3 | failure_diagnosis | so101 | organisers-cubes | 32 | 29/32 = 91% (76%-97%) | 2 missed, 1 dropped_in_transfer |  | tool_offset (family right 2/3) | 87.1 |
| 4 | sort_colours | lrmate | cup20-original | 16 | 8/16 = 50% (28%-72%) | 8 missed |  |  | 48.2 |
| 4 | sort_colours | lrmate | cup42-large | 16 | 16/16 = 100% (81%-100%) | - |  |  | 96.0 |
| 4 | sort_colours | so101 | organisers-cubes | 16 | 14/16 = 88% (64%-96%) | 1 missed, 1 blocked |  |  | 83.4 |
| 5 | stack_two | lrmate | cup20-original | 16 | 8/16 = 50% (28%-72%) | 8 missed |  |  | 49.0 |
| 5 | stack_two | lrmate | cup42-large | 16 | 16/16 = 100% (81%-100%) | - |  |  | 97.7 |
| 5 | stack_two | so101 | organisers-cubes | 16 | 15/16 = 94% (72%-99%) | 1 off_target |  |  | 90.6 |
| 6 | spoken_order | lrmate | cup20-original | 16 | 8/16 = 50% (28%-72%) | 8 missed |  |  | 55.9 |
| 6 | spoken_order | lrmate | cup42-large | 16 | 16/16 = 100% (81%-100%) | - |  |  | 97.3 |
| 6 | spoken_order | so101 | organisers-cubes | 16 | 16/16 = 100% (81%-100%) | - |  |  | 96.4 |
| 7 | tower_three | lrmate | cup20-original | 12 | 6/12 = 50% (25%-75%) | 6 missed |  |  | 56.2 |
| 7 | tower_three | lrmate | cup42-large | 12 | 12/12 = 100% (76%-100%) | - |  |  | 98.1 |
| 7 | tower_three | so101 | organisers-cubes | 12 | 0/12 = 0% (0%-24%) | 12 unreachable |  |  | 14.3 |
| - | surprise_2026 | so101 | organisers-cubes | 8 | 7/8 = 88% (53%-98%) | 1 unreachable |  |  | 86.0 |

`python -m challenge all` on 4 December (layout seeds 1, 2, 3; jitter seeds as in each spec). SO-101: open loop
(`blind`, the organisers' replay), organisers' cubes. LR Mate: camera eyes (2 mm part error, 1 mm tool error), in
the two setups Alastair has tomorrow: `cup20-original` (the 20 mm LB-LS7942 kit cup on a printed adaptor, the
organisers' 25 / 40 / 55 mm cubes; the default) and `cup42-large` (the 42 mm Schmalz cup, our 60 / 75 / 90 mm set,
`--cup 42 --cube-set large`). Score % = mean env points / 140.

What it says:
* **The 20 mm cup with the organisers' cubes fails on the 25 mm red cube about half the time.** Every miss in
  `stack_two` had a pick error of 3.1 to 4.2 mm and every success 2.6 mm or less: the 2.5 mm off-centre allowance
  of docs/HACKATHON_CUBES.md, against a 2 mm camera error. Every spec where each env moves the red cube is at 50 %; `pad_place`
  (red in a third of the envs) 75 %. Fixes to try on the day: average several camera looks before the pick, a
  wrist re-look, or the nudge retry (the diagnosis proposes them).
* **42 mm cup with the large set**: 94 to 100 % on every spec; 2 of 32 drops on `pad_place`.
* **fail_less_pad**: the hidden (12, -10) mm offset is found from the pick errors ((+11.7, -10.1) mm) in both LR
  Mate setups; the correction takes 20 mm/original from 8/32 to 25/32 and 42 mm/large from 15/32 to 30/32 (exact
  McNemar p 1.5e-5 and 6e-5). The SO-101's gripper absorbs most of it (29 -> 31 of 32, not shown).
* **failure_diagnosis**: cause family right in 10 of 11 (20 mm), 6 of 7 (42 mm) and 2 of 3 (SO-101) failed envs.
* **tower_three**: SO-101 0/12 (cannot point down that high, as docs/SO101.md says); LR Mate 6/12 (20 mm, red
  misses) and 12/12 (42 mm) in the simulator.
* **Real-arm plans** (`--backend realarm-plan`, TOUCH limits): every spec passes realarm's check in both setups,
  except `tower_three` with the large set: its release points reach 226 mm, so it is marked
  "sim only on the real arm until R[13]'s limit is raised". With the large set the layout is redrawn (seed 2001 or
  3001) until the carry lines clear the standing cubes under the 150 mm cap.
* Hand-off: the `pad_place` SO-101 payload validates (127 keyframes, grasp / lift / release).

## Limits

* Simulator only (MuJoCo). The SO-101 path imitates the organisers' Isaac Lab setup (same URDF commit, drive
  gains, cubes) but contact, friction and grip differ; numbers rank options better than they predict Isaac rates.
* The SO-101 gripper in our sim is very forgiving: lower friction or 4 to 12 times heavier cubes made no
  difference in a 6-env probe, so `weak_grip` on the SO-101 is modelled as almost no squeeze past contact.
* The LR Mate runs use its camera eyes (`robot_options.lrmate.perception = camera`). Its two setups are the
  20 mm kit cup with the organisers' cubes and the 42 mm Schmalz cup with the large set; the organisers' cubes are
  small for any suction cup (docs/HACKATHON_CUBES.md).
* The diagnosis is a handful of rules on our own telemetry, not Alloy's product; on mixed faults it confuses a
  well-aimed miss caused by noise with a weak grip.
* One cube per colour; no articulated mechanisms, no mobile robots; the wizard's rule parser knows only the
  phrases listed in `challenge/wizard.py`.
