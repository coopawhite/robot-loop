# Results

Every number here comes from `docs/sim-runs.md`, `docs/rl-runs.md` or issues #43, #54 and #83, with its run id. A line starting with TODO is a number that has not landed yet.

## The pitch page's counts

`site/public/pitch.html` shows these counts, each taken on 5 December 2026 by the query or source beside it.

| Count | Value | Source |
|---|---|---|
| Simulator runs | 33 | The 20 rows of `docs/sim-runs.md` and the 13 rows of `docs/rl-runs.md` |
| Simulated attempts | 2,399 | `SELECT count(DISTINCT episode_id) FROM robot.episodes WHERE source='sim'` |
| Real-arm attempts | 86 | `report --from r2 --source robot` read 105 bundles and skipped 19 resets; `SELECT count(DISTINCT episode_id) FROM robot.episodes WHERE source='robot' AND task <> 'reset'` returns 83, without v16's |
| Real towers | 4 | `report --from r2 --source robot`: v7 built 1 of 2 and v12 built 3 of 8 |
| RL training episodes | 12,130 | The 5 `rl_train` runs in `docs/rl-runs.md`: 130 and four of 3000 |
| Policies | 17 | `policies/v0.json` to `policies/v16.json` |
| Pull requests merged | 160 | `gh pr list --state merged --limit 300`, merged on 5 December in Sydney time |

The real-arm table on the page is `report --from r2 --source robot`, which read 86 stack and unstack bundles. Sim-trained is v7, v8, v9, v10 and v16 (`mujoco:seed7`), hybrid is v13 (`local:sim/real=163`), and real-only is v12 and v15:

| Policy | Towers | Steps placed |
|---|---|---|
| v0 | 0/5 | 2/7 |
| v7 | 1/2 | 4/5 |
| v8 | 0/2 | 1/4 |
| v9 | 0/3 | 2/9 |
| v10 | 0/5 | 9/20 |
| v12 | 3/8 | 17/25 |
| v13 | 0/3 | 1/5 |
| v15 | 0/5 | 3/9 |
| v16 | 0/1 | 0/2 |

## Headline results with 95% intervals

Each cell is successes out of tries with its Wilson 95% interval: towers built out of stack runs, and level-0 bricks placed out of level-0 steps tried, so a version that retries a missed pick tries more than once per run. Policies in one run share its seed and schedule. `report` prints every rate this way.

| Evaluation | Run | Policy | Towers | Level 0 placed |
|---|---|---|---|---|
| Full arm, seed 7 | `7ff44c27` | v0 | 0/30 (0%–11%) | 9/49 (10%–31%) |
|  |  | network `v4` | 3/30 (3%–26%) | 27/30 (74%–97%) |
|  |  | network `v8` | 0/30 (0%–11%) | 28/30 (79%–98%) |
| Held-out seed 11 | `30ce6114` | v0 | 0/20 (0%–16%) | 3/38 (3%–21%) |
|  |  | network `v4` | 1/20 (1%–24%) | 19/20 (76%–99%) |
|  |  | network `v8` | 0/20 (0%–16%) | 20/20 (84%–100%) |
| Real arm's look noise, seed 7 | `16f0c1db` | v0 | 22/30 (56%–86%) | 30/30 (89%–100%) |
|  |  | look-trained network | 2/30 (2%–21%) | 30/30 (89%–100%) |
| Calibrated camera (#107), seed 7 | `02dec105` | v0 | 3/10 (11%–60%) | 10/10 (72%–100%) |

## The loop

We measure the cell and put its facts into a calibration file, then run the arm in the sim on Antioch, where a batch of stack runs costs minutes. Each attempt is published as a bundle, and a policy is trained from the attempts and run again to see whether the stack rate rises. The real arm runs the same loop on the same code, so what it learns from its own attempts goes back into the next version.

## JSON policy in the sim

Each version is evaluated on 30 stack runs with seed 7 and no exploration. Seed 7 draws one hidden camera error, (5.32, 7.41) mm, so the rows compare directly. Each cell is bricks placed out of bricks tried at that level of the tower.

| Version | Run | Level 0 | Level 1 | Level 2 | Level 3 | Full towers |
|---|---|---|---|---|---|---|
| v0 | `49579701408e49c68d2482a422583665` | 6/38 | 0/6 | none tried | none tried | 0 of 30 |
| v1 | `36bb04f3d7334ba99b45a4bcdd251fad` | 24/30 | 15/24 | 1/17 | 0/3 | 0 of 30 |
| v2 | `18751a7f85754f05aa8a219da31e42cc` | 30/30 | 24/30 | 4/29 | 0/4 | 0 of 30 |
| v3 | `e9e2529d2a0645688554389dc1fdf539` | 30/30 | 22/32 | 9/22 | 1/9 | 1 of 30 |
| v5 | `713061f376a148f1a316a7f16af15304` | 30/30 | 23/30 | 5/23 | 1/5 | 1 of 30 |
| v9 | `72c34ba8166547b7bc3f649f46418709` | 60/60 | 36/64 | 23/36 | 15/23 | 15 of 60 (25%) |
| v9, repeat | `32c30036dc294d87a33c6e955b9d9691` | 30/30 | 15/32 | 10/15 | 7/10 | 7 of 30 (23.3%) |
| v10 | `b62d99fb9fd247eb8631399c298e4f59` | 60/60 | 45/62 | 32/45 | 26/33 | 26 of 60 (43%) |

The v9 row is 60 stack runs, and its repeat is 30 stack runs on the same seed-7 schedule, so the two are one measurement taken twice and are not 90 independent trials. The v10 row is 60 stack runs, and its corrections differ from v9's by 1.4 mm or less, so part of the step from 25% to 43% is run-to-run chance and the trend from v0 to v10 is the safer thing to show.

The first full tower came in exploration, where each pick gets a random 10 mm added: v2 built one in 1 of 60 stack runs, in run `21c84187d57d48e1b4b930f435ff621c`, with 50 of 77 placed at level 0, 8 of 73 at level 1, 2 of 19 at level 2 and 1 of 2 at level 3.

## RL in the sim

A small network policy is trained on fast one-step stack episodes and tested against version 0 on the same test episodes. Two training runs of 3000 episodes, with seeds 1 and 2, show the same curve. The retrain on main, with seed 3, trains on a harder sim on which version 0 also places fewer steps.

| Run | Seed | v0 placed | RL placed | What the curve did |
|---|---|---|---|---|
| `d23a3c34` | 1 | 0.16 | 0.69 | Mean reward per batch rose from 0.08 at 64 episodes to 0.80 at 2880, and the spread of the pick corrections fell from 6 mm to 2 mm. |
| `33dcddb5` | 2 | 0.20 | 0.68 | Lift failures fell from 145 to 1, and 76 steps ended `not_seated`. |
| `bfdb47fa` | 3 | 0.11 | 0.48 | The retrain on main. Lift failures fell from 129 to 4, and 143 steps ended `not_seated`. Mean reward per batch rose from 0.07 at 64 episodes to 0.67 at 3000. |

On the full arm, run `3fa694ee` evaluated the network policy `v4` and version 0 side by side on 30 stack cycles with seed 7. At level 0 the network placed 28 of 30 bricks, which is 93%, and version 0 placed 10 of 49, which is 20%. At the upper levels the network placed 11 of 36, 4 of 11 and 1 of 4, and it built 1 full tower in 30 cycles against none for version 0.

On seed 11, which no policy trained on, run `30ce6114284f4e2bbb3a583843e41fd0` (20 cycles) put both networks at level 0 at 19/20 for `v4` and 20/20 for `v8`, against 3/38 for version 0. Only `v4` built a tower, 1 of 20, and the stack-rate intervals overlap completely.

A network trained on the real arm's 1.3 mm look noise did not beat version 0. Run `a02f5989bc2e46d1af6309cc81c380e6` placed 179 of 300 test episodes against 271 of 300 for version 0, and failed its improvement check. On the full arm with the same look noise, run `16f0c1db996544c1a58170e4c1297bf0` (seed 7, 30 cycles) built 22 of 30 towers for version 0 and 2 of 30 for that network.

Two caveats apply.

- The JSON policies `v2` and `v3` were fitted to the seed-7 camera error, which points in a random direction. The same run drew its error along the servo's marker-to-cup bias instead, so they missed every pick, and that run does not measure them fairly.
- `v4` trained before the sim's cell moved to the arm's WORLD (#84), and its upper steps end `not_seated` because training seated the lower bricks at a fixed spot. #116 trains on the policy's own base, and the retrain on it is `bfdb47fa`, which landed as `v8`. On the full arm, run `7ff44c2762fd43699e4ea0757347b612` (seed 7, 30 cycles) gave `v8` a stack rate of 0 of 30, with level 0 at 28/30, level 1 at 5/28, level 2 at 1/5 and level 3 at 0/1. It places level 0 as well as `v4`, which placed 27/30 and built 3 of 30 towers in the same run, but does worse higher up. Version 0 placed 9/49 at level 0 and built none.

## Versions

Every policy version in `policies/` and every evaluation of it, the headline evaluation first, from `docs/sim-runs.md` and `docs/rl-runs.md`. A network that trained but has no number yet is named by its run; it takes a number when its pull request opens (`policies/AGENTS.md`). `lrmate_batch` draws a fixed camera error from the seed, (5.32, 7.41) mm for seed 7; `rl_train` and `rl_stack_eval` draw 8 to 12 mm along the measured marker-to-cup bias. An `rl_train` test counts one-step episodes, so it has no stack rate. `scripts/make_models_json.py` turns this table and `policies/*.json` into `site/public/models.json`, which the site's `models.html` charts.

| Version | Type | Trained from | Evaluation | Scenario | Seed | Camera error | Placed by level | Stack rate |
|---|---|---|---|---|---|---|---|---|
| v0 | table JSON | nothing, no corrections | `49579701` | `lrmate_batch` | 7 | fixed | L0 6/38, L1 0/6 | 0 of 30 |
| v0 | | | `eb372cac` | `lrmate_batch` explore | 7 | fixed | L0 17/116, L1 3/27, L2 0/7 | 0 of 60 |
| v0 | | | `3fa694ee` | `rl_stack_eval` | 7 | measured bias | L0 10/49, L1 3/16, L2 1/3, L3 0/1 | 0 of 30 |
| v0 | | | `088aea44` | `rl_stack_eval` | 1 | measured bias | L0 2/16, L1 0/2 | 0 of 10 |
| v1 | table JSON | `eb372cac`, seed 7 | `36bb04f3` | `lrmate_batch` | 7 | fixed | L0 24/30, L1 15/24, L2 1/17, L3 0/3 | 0 of 30 |
| v1 | | | `0a23fef9` | `lrmate_batch` explore | 7 | fixed | L0 17/82, L1 0/25 | 0 of 60 |
| v2 | table JSON | `eb372cac` and `0a23fef9`, seed 7 | `18751a7f` | `lrmate_batch` | 7 | fixed | L0 30/30, L1 24/30, L2 4/29, L3 0/4 | 0 of 30 |
| v2 | | | `21c84187` | `lrmate_batch` explore | 7 | fixed | L0 50/77, L1 8/73, L2 2/19, L3 1/2 | 1 of 60 |
| v2 | | | `3fa694ee` | `rl_stack_eval` | 7 | measured bias | L0 0/90 | 0 of 30 |
| v3 | table JSON | `eb372cac`, `0a23fef9` and `21c84187`, seed 7 | `e9e2529d` | `lrmate_batch` | 7 | fixed | L0 30/30, L1 22/32, L2 9/22, L3 1/9 | 1 of 30 |
| v3 | | | `c5ed80f1` | `lrmate_batch` explore | 7 | fixed | L0 48/76, L1 7/68, L2 0/13 | 0 of 60 |
| v3 | | | `3fa694ee` | `rl_stack_eval` | 7 | measured bias | L0 0/90 | 0 of 30 |
| v4 | RL network | `d23a3c34`, `rl_train` seed 1, 3000 episodes | `3fa694ee` | `rl_stack_eval` | 7 | measured bias | L0 28/30, L1 11/36, L2 4/11, L3 1/4 | 1 of 30 |
| v4 | | | `088aea44` | `rl_stack_eval` | 1 | measured bias | L0 9/10, L1 5/10, L2 1/5, L3 0/1 | 0 of 10 |
| v4 | | | `d23a3c34` | `rl_train` test | 1 | measured bias | L0 81/92, L1 41/67, L2 41/66, L3 44/75 | |
| v5 | table JSON | `eb372cac`, `0a23fef9`, `21c84187` and `c5ed80f1`, seed 7 | not yet | | | | | |
| `33dcddb5`, no number yet | RL network | `33dcddb5`, `rl_train` seed 2, 3000 episodes | `33dcddb5` | `rl_train` test | 2 | measured bias | L0 66/67, L1 55/81, L2 39/71, L3 44/81 | |
| v8 | RL network | `bfdb47fa`, `rl_train` seed 3, 3000 episodes, on main after #116 | `bfdb47fa` | `rl_train` test | 3 | measured bias | L0 70/71, L1 37/82, L2 20/70, L3 18/77 | |

## Real arm

The first attended stack on the real arm is #83, with policy `v0`. Calibration moved the sheet and the cameras by (+11.28, -2.82) mm to meet the arm's WORLD (#84), and `look` is now about 1 to 2 mm from where the arm puts a brick (#54). On the first step, a khaki tall brick from (-347, 455) to the stack spot, all 8 moves answered `arrived`, including the park. The judge said `not_lifted`, because the cup pressed only 5 mm into the brick's top and did not seal. The bundle is `9ebe5e9c65b14d57bd196ec9e13fe2fb`.

The real arm runs `v0`, or a version trained only on real attempts, because the sim's camera errors of 5 to 12 mm are much larger than the real arm's 1 to 2 mm, so a sim-trained correction would push the cup away from the brick (#54).

- Real stack runs by version, from `report --from r2 --source robot` (#215): `v0` built 0 towers in 5 runs, with level 0 at 1/5 at the 5 mm grip press. `v7` built 1 tower in 2 runs. `v10` placed 45% of 20 steps, with level 3 at 0/3. `v12` placed 6 of 6 steps (level 0 2/2, level 1 2/2, level 2 1/1, level 3 1/1) and built 1 full tower in 2 runs.
- The real arm also ran versions trained on sim attempts, so some real results are not `v0` results. One tower of 4 of 4 steps stood from 04:13 to 04:17 UTC (#83). TODO: which file built that tower, which #83 asks Alastair to confirm.
- `v12` is the first version trained only on real attempts: 34 of them, with `trained_on` `r2:robot=34` (#198). Its pick correction for `khaki_tall_2x4` is (-3.29, -6.54) mm. A real attempt has no true pose, so a pick label is the correction of a placed attempt, and 8 of the 10 placed khaki picks ran `v7`, `v9` or `v10` with sim corrections of about (-4, -8.5) mm. So `v12` mostly plays those corrections back rather than measuring the real offset. Runs that alternate `v0` and `v12` give labels that measure it, and `v13` trains from them.
- Placement misses on the real arm grow with the wrist turn: 3.7 mm rms for turns up to 15° and 12.1 mm rms near 90°. The place corrections were learned in WORLD coordinates, while a brick held off the cup's centre turns with the wrist, and the fix, which holds the correction in the brick's frame, is #207 (#83).
- Across all real stack steps, a wrist turn of 45° or more placed 7 of 17, and a smaller turn placed 14 of 19. In the three level-3 drops of `v10` (bundles `3c557228`, `5014866f` and `e7b8caca`), the brick spun in the suction cup during the 90° turn and kept its heading instead of turning with the wrist (#83).

## What we fixed along the way

- A collision guard on every real move, after the wrist camera came within reach of the trolley handrail at Y 540 (#73). The guard is in review as #100.
- Calibration, so that the sim's cell and the arm's WORLD agree (#84), and the flange is aimed so the cup tip lands on the brick (#106).
- The grip seal: the cup now presses 12 mm into a brick's top, set as `grip_press_mm` in `calibration/robot.json` (#115).
- The camera dropout: a lost camera frame pauses the arm run instead of ending it (#81).
