# RL runs

Every Antioch run of `rl_train` and `rl_stack_eval`, one row per run. Times are UTC on 5 December 2026. `sim/AGENTS.md` gives the commands.

## Training runs

`rl_train` tests the trained policy's mean against version 0 on the same test episodes. Placed is the share of one-step test episodes judged `placed`, and the counts per level are placed out of tried, for levels 0 to 3.

| Run | Started | Commit | Login | Episodes | Seed | v0 placed | v0 by level | RL placed | RL by level |
|---|---|---|---|---|---|---|---|---|---|
| `39f2f6aa` | 02:39 | `333407a` | Sam | 130 (test 20) | 1 | 0.10 | 2/7, 0/3, 0/6, 0/4 | 0.30 | 3/7, 0/3, 1/6, 2/4 |
| `d23a3c34` | 02:47 | `333407a`, before #84 and #95 | Sam | 3000 (test 300) | 1 | 0.16 | 27/92, 8/67, 7/66, 5/75 | 0.69 | 81/92, 41/67, 41/66, 44/75 |

## Full-arm evaluations

`rl_stack_eval` runs the full arm through stack and unstack cycles with each version, each cycle from the same layout and camera error. The counts are steps placed out of tried at each stack level, and the stack rate is the share of stack runs that built the whole tower.

| Run | Started | Commit | Login | Cycles | Seed | Network | v0 by level | v0 stack rate | JSON policy | Network by level | Network stack rate |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `3c6cfe09` | 02:42 | `333407a` | Sam | 1 | 1 | untrained | 0/3 at level 0 | 0.00 | none | 0/3 at level 0 | 0.00 |

## What differs between runs

- `39f2f6aa` is a smoke run of 130 episodes with a final batch of two, which the learner skips.
- `3c6cfe09` is a smoke run with an untrained network, which gives the same corrections as version 0. It checks that the full arm runs every version, not that the policy helps.
- `d23a3c34` is the first full training run. Its policy is `policies/v4.pt`. It trained before #84 moved the cell to the arm's WORLD and before #95 gripped bricks by their cup room along and across, so a full-arm evaluation on main measures it on a sim it did not train on. Mean reward per batch rises from 0.08 at 64 episodes to 0.80 at 2880, and the spread of the pick corrections falls from 6 mm to 2 mm.
