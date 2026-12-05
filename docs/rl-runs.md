# RL runs

Every Antioch run of `rl_train` and `rl_stack_eval`, one row per run. Times are UTC on 5 December 2026. `sim/AGENTS.md` gives the commands.

These policies are sim results and never run on the real arm. The fast episodes and `rl_stack_eval` give the cameras an error of 8 to 12 mm along the starter kit servo's marker-to-cup bias, and the policies learn to cancel it. The real arm's look pipeline has no such bias, and its error is about 1.3 mm standard deviation, so the real arm runs version 0 and the table policies it learns from its own attempts.

## Training runs

`rl_train` tests the trained policy's mean against version 0 on the same test episodes. Placed is the share of one-step test episodes judged `placed`, and the counts per level are placed out of tried, for levels 0 to 3.

| Run | Started | Commit | Login | Episodes | Seed | v0 placed | v0 by level | RL placed | RL by level |
|---|---|---|---|---|---|---|---|---|---|
| `39f2f6aa` | 02:39 | `333407a` | Sam | 130 (test 20) | 1 | 0.10 | 2/7, 0/3, 0/6, 0/4 | 0.30 | 3/7, 0/3, 1/6, 2/4 |
| `d23a3c34` | 02:47 | `333407a`, before #84 and #95 | Sam | 3000 (test 300) | 1 | 0.16 | 27/92, 8/67, 7/66, 5/75 | 0.69 | 81/92, 41/67, 41/66, 44/75 |
| `33dcddb5` | 02:55 | `f8b73ba`, before #84 and #95 | Paul | 3000 (test 300) | 2 | 0.20 | 18/67, 16/81, 15/71, 11/81 | 0.68 | 66/67, 55/81, 39/71, 44/81 |

## Full-arm evaluations

`rl_stack_eval` runs the full arm through stack and unstack cycles with each version, each cycle from the same layout and camera error. The counts are steps placed out of tried at each stack level, and the stack rate is the share of stack runs that built the whole tower.

| Run | Started | Commit | Login | Cycles | Seed | Network | v0 by level | v0 stack rate | JSON policy | Network by level | Network stack rate |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `3c6cfe09` | 02:42 | `333407a` | Sam | 1 | 1 | untrained | 0/3 at level 0 | 0.00 | none | 0/3 at level 0 | 0.00 |
| `088aea44` | 03:23 | `1e39eaa` | Sam | 10 | 1 | `v4` | 2/16, 0/2 | 0/10 | none | 9/10, 5/10, 1/5, 0/1 | 0/10 |
| `3fa694ee` | 03:40 | `44e3908` | Sam | 30 | 7 | `v4` | 10/49, 3/16, 1/3, 0/1 | 0/30 | `v2` and `v3`: 0/90 at level 0 each, 0/30 | 28/30, 11/36, 4/11, 1/4 | 1/30 |

## What differs between runs

- `39f2f6aa` is a smoke run of 130 episodes with a final batch of two, which the learner skips.
- `3c6cfe09` is a smoke run with an untrained network, which gives the same corrections as version 0. It checks that the full arm runs every version, not that the policy helps.
- `d23a3c34` is the first full training run. Its policy is `policies/v4.pt`. It trained before #84 moved the cell to the arm's WORLD and before #95 gripped bricks by their cup room along and across, so a full-arm evaluation on main measures it on a sim it did not train on. Mean reward per batch rises from 0.08 at 64 episodes to 0.80 at 2880, and the spread of the pick corrections falls from 6 mm to 2 mm.
- `33dcddb5` is the same training with seed 2, and it reproduces the gain of `d23a3c34`. Its lift failures fall from 145 to 1, while 76 of its steps end `not_seated`.
- `088aea44` and `3fa694ee` evaluate `v4` on the full arm. It places level 0 far more often than version 0, but most of its upper steps end `not_seated`, because training seated the lower bricks at a fixed spot while on the arm they sit where the policy placed the base. #116 trains on the policy's own base.
- In `3fa694ee` the JSON policies `v2` and `v3` miss every pick. They were fitted to `lrmate_batch`'s seed-7 camera error, which points in a random direction, while `rl_stack_eval` draws the camera error along the measured marker-to-cup bias, so their corrections move the cup away from the brick. That run does not measure the JSON policies fairly.
