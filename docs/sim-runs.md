# Sim runs

One row per `lrmate_batch` stack run on Antioch, in the order the runs started. Every run so far uses seed 7, which draws a hidden camera error of (5.32, 7.41) mm, so their numbers compare directly. An exploration run adds a random offset of up to 10 mm to each pick, or 5 mm where it says so; an eval run adds nothing. Calibration is `sheet_to_world` x and y in `calibration/robot.json`. Levels count the stack steps placed out of those tried. A run with `camera=real` says so in its Policy cell; it hides the real arm's camera error, drawn from `real_arm` in `cell/noise_model.json`, in place of seed 7's.

| Run | Started (UTC) | Commit | Policy | Seed | Explore | Calibration x, y | Placed by level | Stack rate |
|---|---|---|---|---|---|---|---|---|
| eb372cacf90c449f8aeb35978a550ee9 | 2026-12-05 01:56 | 80603f9 | v0 | 7 | on | 20.98, 588.15 | L0 17/116, L1 3/27, L2 0/7 | 0 of 60 |
| 36bb04f3d7334ba99b45a4bcdd251fad | 2026-12-05 02:19 | e145de3 with v1 | v1 | 7 | off | 20.98, 588.15 | L0 24/30, L1 15/24, L2 1/17, L3 0/3 | 0 of 30 |
| 0a23fef92e234e74b406afbf8914357c | 2026-12-05 02:27 | 1c3af6f with v1 | v1 | 7 | on | 20.98, 588.15 | L0 17/82, L1 0/25 | 0 of 60 |
| 49579701408e49c68d2482a422583665 | 2026-12-05 02:33 | 4380a4e | v0 | 7 | off | 20.98, 588.15 | L0 6/38, L1 0/6 | 0 of 30 |
| 18751a7f85754f05aa8a219da31e42cc | 2026-12-05 02:53 | 61201f9 | v2 | 7 | off | 20.98, 588.15 | L0 30/30, L1 24/30, L2 4/29, L3 0/4 | 0 of 30 |
| 21c84187d57d48e1b4b930f435ff621c | 2026-12-05 03:02 | cc45997 | v2 | 7 | on | 20.98, 588.15 | L0 50/77, L1 8/73, L2 2/19, L3 1/2 | 1 of 60 |
| c5ed80f1ba4e4c55bf52555955e15e92 | 2026-12-05 03:16 | dc0e0af | v3 | 7 | on | 32.26, 585.33 | L0 48/76, L1 7/68, L2 0/13 | 0 of 60 |
| e9e2529d2a0645688554389dc1fdf539 | 2026-12-05 03:29 | a3ed45d | v3 | 7 | off | 32.26, 585.33 | L0 30/30, L1 22/32, L2 9/22, L3 1/9 | 1 of 30 |
| 4c4422aa0475478e8840ce5cc10baeda | 2026-12-05 03:36 | a9eb9d6 | v5 | 7 | on | 32.26, 585.33 | L0 53/75, L1 10/80, L2 1/20, L3 0/1 | 0 of 60 |
| 24b20e80459149868faa7b790550c714 | 2026-12-05 03:52 | f1d2d16 | v6 | 7 | on | 32.26, 585.33 | L0 51/78, L1 7/69, L2 0/13 | 0 of 60 |
| 713061f376a148f1a316a7f16af15304 | 2026-12-05 03:58 | 8a6ced3 | v5 | 7 | off | 32.26, 585.33 | L0 30/30, L1 23/30, L2 5/23, L3 1/5 | 1 of 30 |
| 373367709fbb4fac833f240909ce86f2 | 2026-12-05 04:06 | ffcb9f9 | v7 | 7 | on, 5 mm | 32.26, 585.33 | L0 60/60, L1 22/60, L2 8/22, L3 0/9 | 0 of 60 |
| 6a0c61ffdb794fa89637940b79f4bca9 | 2026-12-05 04:21 | 83e7e0c | v9 | 7 | on, 5 mm | 32.26, 585.33 | L0 59/60, L1 18/61, L2 5/20, L3 2/7 | 2 of 60 |
| 72c34ba8166547b7bc3f649f46418709 | 2026-12-05 04:34 | 60d7f24 | v9 | 7 | off | 32.26, 585.33 | L0 60/60, L1 36/64, L2 23/36, L3 15/23 | 15 of 60 |
| b62d99fb9fd247eb8631399c298e4f59 | 2026-12-05 04:45 | c63064e | v10 | 7 | off | 32.26, 585.33 | L0 60/60, L1 45/62, L2 32/45, L3 26/33 | 26 of 60 |
| 6a57fbadb995426dbbe5fb2cb9533bee | 2026-12-05 04:58 | 0040200 | v10 | 7 | on, 5 mm | 32.26, 585.33 | L0 58/60, L1 17/58, L2 8/19, L3 4/8 | 4 of 60 |
| 2e07132a89094e6f9ea0df17c64dae40 | 2026-12-05 05:12 | 0dd091f | v11 | 7 | off | 32.26, 585.33 | L0 60/60, L1 41/62, L2 31/41, L3 21/33 | 21 of 60 |
| 0f6504a85ea2468fafdb36dbc8c0933a | 2026-12-05 05:22 | 4d525c2 | v0, camera=real (-0.17, 1.05) mm | 7 | on | 32.26, 585.33 | L0 55/74, L1 11/67, L2 3/13, L3 1/4 | 1 of 60 |
| 9d2baf497ee74e8385cff8d018ea6915 | 2026-12-05 05:41 | d4476f3 | v13, camera=real (-0.17, 1.05) mm | 7 | off | 32.26, 585.33 | L0 60/60, L1 50/60, L2 6/50, L3 2/6 | 2 of 60 |
| 5003cbe79be74513a3e23f8078104a85 | 2026-12-05 05:48 | d4476f3 | v0, camera=real (-0.17, 1.05) mm | 7 | off | 32.26, 585.33 | L0 60/60, L1 58/60, L2 57/58, L3 55/57 | 55 of 60 |

## Policies

- v1 comes from eb372. Its pick correction for `khaki_tall_2x4` is (-3.07, -5.25) mm.
- v2 comes from eb372 and 0a23fef9. Its pick correction for `khaki_tall_2x4` is (-2.78, -7.03) mm. Its place corrections are (-3.26, -3.68) mm at level 0, and (-4.46, -3.61) mm with 1 mm of press at level 1.

- v3 comes from eb372, 0a23fef9 and 21c84187. Its pick corrections are (-3.41, -7.64) mm for `khaki_tall_2x4` and (-2.26, -3.86) mm for `yellow_2x4`. Its place corrections are at khaki levels 0 and 1, the latter with 2 mm of press, and at yellow level 2 with 1 mm of press.

- v4 is the RL network policy (#113).
- v5 continues the JSON line from v3, trained from eb372, 0a23fef9, 21c84187 and c5ed80f1. Its pick correction for `khaki_tall_2x4` is (-3.55, -7.79) mm. Its place press is 3 mm at khaki level 1 and 2 mm at yellow level 2.

- v6 builds on v5, trained from the five seed-7 exploration batches with press counted only from bricks that landed within 3 mm and capped at 2 mm (#120). Its pick corrections are (-3.76, -7.99) mm for `khaki_tall_2x4` and (-2.09, -5.39) mm for `yellow_2x4`, and its press is 2 mm at khaki level 1 and yellow level 2.

- v7 builds on v6, trained from the six seed-7 exploration batches. Its pick corrections are (-3.90, -8.14) mm for `khaki_tall_2x4` and (-2.09, -5.39) mm for `yellow_2x4`.

- v8 is the RL network policy (#149).
- v9 builds on v7, trained from the seven seed-7 exploration batches. Its pick corrections are (-3.91, -8.07) mm for `khaki_tall_2x4` and (-1.56, -6.16) mm for `yellow_2x4`, and it has the first place correction at yellow level 3.

- v10 builds on v9, trained from the eight seed-7 exploration batches, 1232 attempts. It moves little from v9; its largest change is 2 mm of press at yellow level 3.

- v11 builds on v10, trained from the nine seed-7 exploration batches, 1389 attempts.

- v13 builds on v0, trained only from the `camera=real` batch 0f6504a8, 163 attempts. Its pick corrections are (-0.55, -1.42) mm for `khaki_tall_2x4` and (-0.28, 3.43) mm for `yellow_2x4`, and it presses 1 mm at khaki level 1. It is sim-trained, so the real arm does not run it.

## What limits the stack rate

Seating, not picking, limits the stack rate. In batch 37336770 (v7, 5 mm exploration), every level-0 step placed its brick and only one pick failed to lift, but 58 of the 61 failures were `not_seated`: the brick came down on the target and rests flat on the studs, 6.8 mm high. Every brick that seated was within 1.0 mm of the brick below it, so the sim seats a brick only inside a window of about 1 mm. Perception measured the real arm's stud capture at about 4.75 mm (#54), and the sim sets each brick down above the studs without the cup's push, so the sim probably understates the success at levels 1 to 3.

## On the real arm's camera error

With the real arm's camera error of about 1 mm, v0 stacks 55 of 60 in the sim, and v13, trained on one exploration batch of that error, stacks 2 of 60. v13's corrections are as large as 3.4 mm, larger than the error they correct, so they move the brick off a target that v0 already hits. Nearly all of v13's failures are `not_seated` at yellow level 2, where its correction of (2.97, -0.44) mm rests on 13 attempts.

## Changes on main between runs

- #24 (01:44) trains place corrections per `kind@level` with `press`. v1 predates it, and v2 uses it.
- #62 (02:12) makes the cameras wait up to 600 s for a new session's first frame.
- #72 (02:24) runs a sitting's sim runs on one warm session.
- #22 renames the 2x4 brick `yellow_2x4`. eb372's rows name it `off_white_2x4`.
- #120 counts press only from bricks that landed within 3 mm of the target, and caps it at 2 mm.
- #84 (e9f2d4b, 03:02) moves the sheet, the cameras and the URDF's sheet and camera joints by (+11.28, -2.82) mm, so `sheet_to_world` is x 32.26, y 585.33. The stack spot and the free spots don't move, and the sim's camera error comes from the seed, so runs before and after it compare directly.
