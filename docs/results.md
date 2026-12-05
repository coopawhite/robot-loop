# Results

Every number here comes from `docs/sim-runs.md`, `docs/rl-runs.md` or issues #43, #54 and #83, with its run id. A line starting with TODO is a number that has not landed yet.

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

The first full tower came in exploration, where each pick gets a random 10 mm added: v2 built one in 1 of 60 stack runs, in run `21c84187d57d48e1b4b930f435ff621c`, with 50 of 77 placed at level 0, 8 of 73 at level 1, 2 of 19 at level 2 and 1 of 2 at level 3.

## RL in the sim

A small network policy is trained on fast one-step stack episodes and tested against version 0 on the same test episodes. Two training runs of 3000 episodes, with seeds 1 and 2, show the same curve.

| Run | Seed | v0 placed | RL placed | What the curve did |
|---|---|---|---|---|
| `d23a3c34` | 1 | 0.16 | 0.69 | Mean reward per batch rose from 0.08 at 64 episodes to 0.80 at 2880, and the spread of the pick corrections fell from 6 mm to 2 mm. |
| `33dcddb5` | 2 | 0.20 | 0.68 | Lift failures fell from 145 to 1, and 76 steps ended `not_seated`. |

On the full arm, run `3fa694ee` evaluated the network policy `v4` and version 0 side by side on 30 stack cycles with seed 7. At level 0 the network placed 28 of 30 bricks, which is 93%, and version 0 placed 10 of 49, which is 20%. At the upper levels the network placed 11 of 36, 4 of 11 and 1 of 4, and it built 1 full tower in 30 cycles against none for version 0.

Two caveats apply.

- The JSON policies `v2` and `v3` were fitted to the seed-7 camera error, which points in a random direction. The same run drew its error along the servo's marker-to-cup bias instead, so they missed every pick, and that run does not measure them fairly.
- The retrain is pending. `v4` trained before the sim's cell moved to the arm's WORLD (#84), and its upper steps end `not_seated` because training seated the lower bricks at a fixed spot. #116 trains on the policy's own base. TODO: the retrained network's run id and its stack rate.

## Real arm

The first attended stack on the real arm is #83, with policy `v0`. Calibration moved the sheet and the cameras by (+11.28, -2.82) mm to meet the arm's WORLD (#84), and `look` is now about 1 to 2 mm from where the arm puts a brick (#54). On the first step, a khaki tall brick from (-347, 455) to the stack spot, all 8 moves answered `arrived`, including the park. The judge said `not_lifted`, because the cup pressed only 5 mm into the brick's top and did not seal. The bundle is `9ebe5e9c65b14d57bd196ec9e13fe2fb`.

The real arm runs `v0`, or a version trained only on real attempts, because the sim's camera errors of 5 to 12 mm are much larger than the real arm's 1 to 2 mm, so a sim-trained correction would push the cup away from the brick (#54).

- TODO: steps placed and stack rate of the first attended stack after the grip fix.
- TODO: the stack rate of `v0` over a full attended run, as the real-arm baseline.
- TODO: the first version trained on real attempts, and its stack rate against `v0`.

## What we fixed along the way

- A collision guard on every real move, after the wrist camera came within reach of the trolley handrail at Y 540 (#73). The guard is in review as #100.
- Calibration, so that the sim's cell and the arm's WORLD agree (#84), and the flange is aimed so the cup tip lands on the brick (#106).
- The grip seal: the cup now presses 12 mm into a brick's top, set as `grip_press_mm` in `calibration/robot.json` (#115).
- The camera dropout: a lost camera frame pauses the arm run instead of ending it (#81).
