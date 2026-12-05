# RL runs

Every Antioch run of `rl_train` and `rl_stack_eval`, one row per run. Times are UTC on 5 December 2026. `sim/AGENTS.md` gives the commands.

These policies are sim results, and by Alastair's choice as the operator the real arm runs them too, through `arm_forever`. With `camera=servo` (the default), the fast episodes and `rl_stack_eval` give the cameras an error of 8 to 12 mm along the starter kit servo's marker-to-cup bias, and the policies learn to cancel it. `camera=look` instead uses about 1.3 mm standard deviation without that marker bias. The real arm runs version 0, the table policies it learns from its own attempts, and the newest table and network policies from the sim in turn.

## Training runs

`rl_train` tests the trained policy's mean against version 0 on the same test episodes. Placed is the share of one-step test episodes judged `placed`, and the counts per level are placed out of tried, for levels 0 to 3.

| Run | Started | Commit | Login | Episodes | Seed | v0 placed | v0 by level | RL placed | RL by level |
|---|---|---|---|---|---|---|---|---|---|
| `39f2f6aa` | 02:39 | `333407a` | Sam | 130 (test 20) | 1 | 0.10 | 2/7, 0/3, 0/6, 0/4 | 0.30 | 3/7, 0/3, 1/6, 2/4 |
| `d23a3c34` | 02:47 | `333407a`, before #84 and #95 | Sam | 3000 (test 300) | 1 | 0.16 | 27/92, 8/67, 7/66, 5/75 | 0.69 | 81/92, 41/67, 41/66, 44/75 |
| `33dcddb5` | 02:55 | `f8b73ba`, before #84 and #95 | Paul | 3000 (test 300) | 2 | 0.20 | 18/67, 16/81, 15/71, 11/81 | 0.68 | 66/67, 55/81, 39/71, 44/81 |
| `bfdb47fa` | 03:43 | `2cf935e`, with #84, #95 and #116 | Paul | 3000 (test 300) | 3 | 0.11 | 18/71, 5/82, 5/70, 6/77 | 0.48 | 70/71, 37/82, 20/70, 18/77 |
| `a02f5989` | 04:00 | `8a6ced3`, look camera | Sam | 3000 (test 300) | 4 | 0.90 | 80/80, 61/71, 66/76, 64/73 | 0.60 | 79/80, 37/71, 30/76, 33/73 |
| `0a4058f9` | 05:52 | `9027d99`, look, place penalty 1 | Sam | 640 (test 100) | 4 | 0.94 | 32/32, 19/23, 22/22, 21/23 | 0.71 | 32/32, 17/23, 12/22, 10/23 |
| `137799fe` | 06:00 | `9027d99`, look, place penalty 0.25 | Sam | 640 (test 100) | 4 | 0.94 | 32/32, 19/23, 22/22, 21/23 | 0.73 | 31/32, 19/23, 10/22, 13/23 |
| `7b48e761` | 06:11 | `9027d99`, look, place penalty 0 | Sam | 640 (test 100) | 4 | 0.96 | 32/32, 20/23, 22/22, 22/23 | 0.75 | 32/32, 15/23, 12/22, 16/23 |

## Full-arm evaluations

`rl_stack_eval` runs the full arm through stack and unstack cycles with each version, each cycle from the same layout and camera error. The counts are steps placed out of tried at each stack level, and the stack rate is the share of stack runs that built the whole tower.

| Run | Started | Commit | Login | Cycles | Seed | Network | v0 by level | v0 stack rate | JSON policy | Network by level | Network stack rate |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `3c6cfe09` | 02:42 | `333407a` | Sam | 1 | 1 | untrained | 0/3 at level 0 | 0.00 | none | 0/3 at level 0 | 0.00 |
| `088aea44` | 03:23 | `1e39eaa` | Sam | 10 | 1 | `v4` | 2/16, 0/2 | 0/10 | none | 9/10, 5/10, 1/5, 0/1 | 0/10 |
| `3fa694ee` | 03:26 | `44e3908` | Sam | 30 | 7 | `v4` | 10/49, 3/16, 1/3, 0/1 | 0/30 | `v2` and `v3`: 0/90 at level 0 each, 0/30 | 28/30, 11/36, 4/11, 1/4 | 1/30 |
| `7ff44c27` | 04:33 | `47b118c` | Paul | 30 | 7 | `v8`, with `v4` in `tables` | 9/49, 2/14, 1/2, 0/1 | 0/30 | `v4` (network): 27/30, 12/34, 5/13, 3/5, 3/30 | 28/30, 5/28, 1/5, 0/1 | 0/30 |
| `30ce6114` | 04:35 | `a79cb7f` | Paul | 20 | 11 | `v8`, with `v4` and `v9` in `tables` | 3/38, 0/8 | 0/20 | `v4` (network): 19/20, 5/27, 2/5, 1/2, 1/20; `v9`: 0/60 at level 0, 0/20 | 20/20, 6/20, 1/6, 0/1 | 0/20 |
| `16f0c1db` | 04:37 | `e097a4e`, look camera | Sam | 30 | 7 | `a02f5989`'s network, not committed | 30/30, 26/30, 24/26, 22/24 | 22/30 | none | 30/30, 16/30, 3/16, 2/3 | 2/30 |
| `165205f4` | 05:13 | `0040200`, look A/B control | Sam | 30 | 7 | `a02f5989`'s network | 30/30, 26/30, 24/26, 22/24 | 22/30 | none | 30/30, 16/30, 3/16, 2/3 | 2/30 |
| `596625b6` | 05:26 | `8ba2945`, look A/B candidate (#139) | Sam | 30 | 7 | `a02f5989`'s network | 30/30, 29/30, 22/31, 20/22 | 20/30 | none | 30/30, 10/30, 3/10, 0/3 | 0/30 |
| `e3dc8db8` | 06:18 | `9027d99`, look | Sam | 10 | 7 | `0a4058f9`, penalty 1 | 10/10, 8/10, 7/8, 7/7 | 7/10 | none | 10/10, 5/12, 2/5, 2/2 | 2/10 |
| `effcd34c` | 06:22 | `9027d99`, look | Sam | 10 | 7 | `137799fe`, penalty 0.25 | 10/10, 9/10, 7/9, 7/7 | 7/10 | none | 10/10, 6/10, 4/6, 2/4 | 2/10 |
| `734c62dd` | 06:25 | `9027d99`, look | Sam | 10 | 7 | `7b48e761`, penalty 0 | 10/10, 9/10, 9/9, 9/9 | 9/10 | none | 10/10, 1/10, 0/3, not reached | 0/10 |

## What differs between runs

- `39f2f6aa` is a smoke run of 130 episodes with a final batch of two, which the learner skips.
- `3c6cfe09` is a smoke run with an untrained network, which gives the same corrections as version 0. It checks that the full arm runs every version, not that the policy helps.
- `d23a3c34` is the first full training run. Its policy is `policies/v4.pt`. It trained before #84 moved the cell to the arm's WORLD and before #95 gripped bricks by their cup room along and across, so a full-arm evaluation on main measures it on a sim it did not train on. Mean reward per batch rises from 0.08 at 64 episodes to 0.80 at 2880, and the spread of the pick corrections falls from 6 mm to 2 mm.
- `33dcddb5` is the same training with seed 2, and it reproduces the gain of `d23a3c34`. Its lift failures fall from 145 to 1, while 76 of its steps end `not_seated`.
- `088aea44` and `3fa694ee` evaluate `v4` on the full arm. It places level 0 far more often than version 0, but most of its upper steps end `not_seated`, because training seated the lower bricks at a fixed spot while on the arm they sit where the policy placed the base. #116 trains on the policy's own base.
- In `3fa694ee` the JSON policies `v2` and `v3` miss every pick. They were fitted to `lrmate_batch`'s seed-7 camera error, which points in a random direction, while `rl_stack_eval` draws the camera error along the measured marker-to-cup bias, so their corrections move the cup away from the brick. That run does not measure the JSON policies fairly.

- `bfdb47fa` trains on the policy's own base (#116), with the measured cell (#84) and the cup room along and across (#95). Its policy is `policies/v8.pt`. It lifts every brick but 4 of 300, and most of its misses are upper bricks resting on the studs of its own base. Mean reward per batch rises from 0.07 at 64 episodes to 0.67 at 3000.

- `7ff44c27` compares version 0 with networks `v4` and `v8` on the full arm. `v4` builds 3 of 30 towers and version 0 none. Both networks place level 0 in 27 or more of 30 tries, against 9 of 49 for version 0. `v8` ends 18 of its 28 level-1 steps `not_seated` on its own base, so training on the policy's own base has not yet improved seating on the full arm.

- `a02f5989` trains with `camera=look`: no marker bias and the real arm's 1.3 mm look noise. Version 0 places 90% of test steps and the policy 60%. The policy learns place corrections of 1 to 6 mm that change with the brick's kind, angle and level. Those cost nothing on the plate, where the judge allows 10 mm, but they put each upper brick a few millimetres off its own base, and 102 of its 300 test steps end `not_seated` against 20 for version 0. The policy cannot see where the base stands, so without a bias to cancel it has nothing to gain and drifts. Its policy is not committed.

- `30ce6114` evaluates on seed 11, which no policy trained on. Both networks place level 0 in 19 or 20 of 20 tries, against 3 of 38 for version 0, so the level-0 gain holds beyond seed 7. Table policy `v9` misses every pick for the same reason as `v2` and `v3` in `3fa694ee`.
- `16f0c1db` runs the full arm with `camera=look`. Version 0 builds 22 of 30 towers and the look-trained network 2 of 30, which confirms on full towers the drift that `a02f5989` shows in its test.

## Sam's run records and artifacts

The first five runs passed their scenario checks. The look-camera training and evaluations failed their improvement checks after completing every episode or cycle. The full-stack check accepts a network stack rate equal to version 0; a passing check alone does not establish an improvement.

| Run | Antioch record |
|---|---|
| Training smoke | [39f2f6aa63d64896b991dde67efb235d](https://console.antioch.com/scenarios/39f2f6aa63d64896b991dde67efb235d?org_id=org_HnzN6KJUhcYpReO2) |
| Untrained stack smoke | [3c6cfe09b80146b7880e938c051fe244](https://console.antioch.com/scenarios/3c6cfe09b80146b7880e938c051fe244?org_id=org_HnzN6KJUhcYpReO2) |
| Full training | [d23a3c341da34e83800757463a1740b9](https://console.antioch.com/scenarios/d23a3c341da34e83800757463a1740b9?org_id=org_HnzN6KJUhcYpReO2) |
| Ten-cycle evaluation | [088aea44aec2469eadcf5585aff966b5](https://console.antioch.com/scenarios/088aea44aec2469eadcf5585aff966b5?org_id=org_HnzN6KJUhcYpReO2) |
| Four-policy evaluation | [3fa694ee3a11422498e2e5517f4b1c95](https://console.antioch.com/scenarios/3fa694ee3a11422498e2e5517f4b1c95?org_id=org_HnzN6KJUhcYpReO2) |
| Look-camera training | [a02f5989bc2e46d1af6309cc81c380e6](https://console.antioch.com/scenarios/a02f5989bc2e46d1af6309cc81c380e6?org_id=org_HnzN6KJUhcYpReO2) |
| Look-camera stack evaluation | [16f0c1db996544c1a58170e4c1297bf0](https://console.antioch.com/scenarios/16f0c1db996544c1a58170e4c1297bf0?org_id=org_HnzN6KJUhcYpReO2) |

The full training record holds `v1.pt`, `v1.json`, `curve.json` and `episodes.jsonl`; its network landed as `policies/v4.pt` and `policies/v4.json` in #113. The test placed 207/300 steps against version 0's 47/300. The 47-batch reward curve starts at 0.0755 after 64 episodes and ends at 0.8626 after 3000. The weights occupy 42,845 bytes.

The four-policy evaluation ran for 10m22s with seed 7, 30 cycles per policy and speed 5. Its submitted command used one exact parameter row:

```bash
uv run antioch scenario run rl_stack_eval --rows '[{"seed":7,"cycles":30,"policy":"policies/v4.json","tables":"policies/v2.json,policies/v3.json"}]' --timeout 75m --no-stream --session SESSION_ID
```

`--set tables=policies/v2.json,policies/v3.json` expands into two runs in SDK 0.5.748; `--rows` preserves the two paths as one string. The source was `44e3908`, and the warm session used simulator image digest `sha256:b5cbde97c4007cef10bc2a932c5582af0fd1813cc1c91f84863e64c7bb387ccf`.

One complete tower in 30 cycles is an observed result, not evidence of reliable stacking. Network v4 also placed 1/2 attempted `unstack@3` steps. The first five runs used Sam's session `ses-71T875YVB7P42NX6DT7D5E81Y4`, released after the four-policy evaluation. Follow-up work is coordinated in #54.

### Look-camera result

`a02f5989` completed 3000 training episodes with seed 4, batch 64 and 300 test steps per policy in 35m11s. Version 0 placed 271/300 steps (90.33%); the network placed 179/300 (59.67%). The network had 102 `not_seated` outcomes and 19 drops, against version 0's 20 and 9. Neither had lift failures. Its 47-batch reward curve rose from 0.4333 at episode 64 to 0.7241 at episode 3000, but this did not translate into an improvement over version 0.

`16f0c1db` evaluated that unchanged network with `camera=look`, seed 7, 30 cycles, speed 5 and no additional table policies. It completed in 12m43s. Version 0 built 22/30 towers (73.33%); the network built 2/30 (6.67%), failing the stack-rate check. Both placed level 0 in 30/30 attempts; the regression is at upper levels. All attempted unstack steps succeeded: 22/22 per level for version 0 and 2/2 per level for the network. This policy does not improve stacking under the look-camera model.

The training artifacts remain named `v1.pt` and `v1.json` within the run; they have no assigned repository policy version. Evaluation synced an unchanged copy at `policies/rl-look-seed4/v1.json`. Local evidence is in `outputs/rl-look/` and `outputs/rl-look-eval/`. The evaluation's `bundles.tar.gz` contains 285 episode MCAPs and 1,140 images. Its SHA256 was verified as `2efd012f96e762f4f8bf917e1052e92047a598ed21ede02039d45f8eeebbd965`. Publishing this policy-nested archive is tracked in #145 and #148.

Both look runs used session `ses-2A2F4V09X86VT8MBREC3GZQSFH` and simulator image digest `sha256:1004859df8e5e46b6ef060b32a0fe30a991a1b7e861ac3519eee8d41250dba08`. The session was released after the evaluation.

### Observed-brick targeting A/B (#139)

The [control run 165205f424f947058bdca5d59a1e8e67](https://console.antioch.com/scenarios/165205f424f947058bdca5d59a1e8e67?org_id=org_HnzN6KJUhcYpReO2) used fixed-spot targeting at `0040200` and took 13m39s. The [candidate run 596625b6e96b4eaabf71ac8c6e1d227b](https://console.antioch.com/scenarios/596625b6e96b4eaabf71ac8c6e1d227b?org_id=org_HnzN6KJUhcYpReO2) used `8ba2945` on `research/54-look-target-ab`: #139's `e93edc4` cherry-picked onto that same base, aiming upper levels at the observed brick below. It took 7m38s. Candidate validation passed 473 tests, 9 subtests and ruff.

Both runs used `camera=look`, seed 7, 30 cycles per policy, speed 5 and identical seed-4 network weights. They ran sequentially in Sam's session `ses-105JXQK82RTWV9575MDWJEJTS5`, with simulator image digest `sha256:1004859df8e5e46b6ef060b32a0fe30a991a1b7e861ac3519eee8d41250dba08`. The control exactly reproduced `16f0c1db`'s complete-tower and per-level counts.

| Policy | Fixed spot, towers (95% Wilson) | Observed brick below, towers (95% Wilson) |
|---|---|---|
| v0 | 22/30, 73.3% (55.6–85.8%) | 20/30, 66.7% (48.8–80.8%) |
| Look-trained network | 2/30, 6.7% (1.8–21.3%) | 0/30, 0.0% (0.0–11.4%) |

Observed-brick targeting improves v0's level-1 placements from 26/30 to 29/30 but reduces level-2 placements from 24/26 to 22/31. The network's level-1 placements fall from 16/30 to 10/30. All attempted v0 unstack steps succeed in both runs, as do the control network's; the candidate network completes no tower to unstack. Every policy completes all 30 cycles. Both runs fail the network-versus-v0 stack-rate check.

Verdict: no observed benefit; retain fixed-spot targeting and do not merge #139 on this evidence. The marginal tower-rate intervals overlap; these intervals describe each rate, not a paired treatment-effect test, and do not establish a statistically clear regression.

Evidence is downloaded under `outputs/rl-look-target-ab/{control,candidate}/`. Both archive and log checksums match Antioch. The control archive contains 285 MCAPs and 1,140 images (SHA256 `9d77e583d555c734771629dab8f724f2f498024375cf132f413e9aba8ed9872c`); the candidate contains 266 MCAPs and 1,064 images (SHA256 `370130994f76b379054b427b91565e68c54e7c0c8ef16cfba2b1d98ebbb44f6b`). Publishing handoff is on #145. The session is released.

### Short placement-penalty screen (#227)

Three fresh networks trained at `9027d99` on 640 episodes each, seed 4, batch 64, `camera=look`, with 100 test episodes per policy. The training-only coefficient penalizes squared bounded place XY displacement in units of 10 mm; pick and angle corrections are not penalized. This source also seeds PyTorch before constructing the network. All three coefficients share that initialization fix; older training runs are not matched controls.

| Penalty | Training record | Full-stack record |
|---|---|---|
| 0 | [7b48e761e8904f0ba9ec898bb72e54e4](https://console.antioch.com/scenarios/7b48e761e8904f0ba9ec898bb72e54e4?org_id=org_HnzN6KJUhcYpReO2) | [734c62ddf6df4eb4b6088540eb9a5b7d](https://console.antioch.com/scenarios/734c62ddf6df4eb4b6088540eb9a5b7d?org_id=org_HnzN6KJUhcYpReO2) |
| 0.25 | [137799fe158b42ffab5a6c264c98dd38](https://console.antioch.com/scenarios/137799fe158b42ffab5a6c264c98dd38?org_id=org_HnzN6KJUhcYpReO2) | [effcd34c449f4a50a63f38261d3efb12](https://console.antioch.com/scenarios/effcd34c449f4a50a63f38261d3efb12?org_id=org_HnzN6KJUhcYpReO2) |
| 1 | [0a4058f9e2324445800390524b3e29b1](https://console.antioch.com/scenarios/0a4058f9e2324445800390524b3e29b1?org_id=org_HnzN6KJUhcYpReO2) | [e3dc8db8fcd14918940c48c71f5923fc](https://console.antioch.com/scenarios/e3dc8db8fcd14918940c48c71f5923fc?org_id=org_HnzN6KJUhcYpReO2) |

All six runs completed their episodes or cycles and failed their network-versus-v0 improvement checks. All networks passed the artifact-size check (42,845 bytes). Full-stack screens used seed 7, ten cycles per policy and speed 5, without additional table policies. All attempted unstack steps succeeded. Step denominators include retries: the penalty-1 network's 5/12 at level 1 is not a count of twelve towers.

| Penalty | Network towers, 95% Wilson | v0 towers, 95% Wilson |
|---|---|---|
| 0 | 0/10, 0.0–27.8% | 9/10, 59.6–98.2% |
| 0.25 | 2/10, 5.7–51.0% | 7/10, 39.7–89.2% |
| 1 | 2/10, 5.7–51.0% | 7/10, 39.7–89.2% |

The initial training batch has identical task reward (0.3874), placed rate (0.1875) and sampled place cost (0.8325) for all coefficients. Test v0 nevertheless varies from 94/100 to 96/100, and full-stack v0 from 7/10 to 9/10. Matching seeds do not guarantee identical realized outcomes. Fast training tests reset the environment RNG but not the body's camera-noise RNG; physical state also persists. Full-stack evaluation resets both RNGs per cycle but still shows variation. These marginal intervals are not a paired treatment-effect test.

On the same 640 saved control-training observations, deterministic place-XY RMS by level is 2.80/3.38/3.09/3.09 mm for penalty 0, 2.40/2.78/2.30/2.44 mm for 0.25, and 0.70/0.78/1.15/1.31 mm for 1. This is a common-input diagnostic, not held-out performance. Penalty 1 shrinks the intended correction, but retains pick-XY RMS of 2.67–3.07 mm and place-angle RMS of 1.48–1.76 degrees. Its tower failures include pickup and seating failures. Penalty 0.25's eight failed stack attempts are all `not_seated`; its place-angle RMS is 3.43–4.23 degrees.

Decision: the two penalties meet the prewritten exploratory advancement threshold of two additional towers out of ten over the zero-penalty learner. Neither approaches v0, and the gain is not statistically established. Advance only coefficient 1, which ties 0.25 in tower count and reduces place translation most, to a fresh 3000-episode run. Follow with 30-cycle evaluations on seed 7 and held-out seed 11 before judging whether longer training helps. No policy is promoted. Follow-up [38ae261751984572825f382c44a79d1d](https://console.antioch.com/scenarios/38ae261751984572825f382c44a79d1d?org_id=org_HnzN6KJUhcYpReO2) was submitted at the same source, seed 4, batch 64, test 300 and penalty 1; results are pending.

Reproduce the short training screen from `9027d99`:

```bash
UV_FROZEN=1 uv run antioch scenario run rl_train --set episodes=640 --set batch=64 --set test=100 --set seed=4 --set camera=look --set place_penalty=0,0.25,1 --timeout 20m --no-stream --session SESSION_ID
```

Download each run's `v1.pt` and `v1.json` into its own policy folder, then run `rl_stack_eval --set camera=look --set seed=7 --set cycles=10 --set speed=5 --set policy=POLICY_FOLDER/v1.json --timeout 30m --no-stream --session SESSION_ID` through the same CLI. Artifact version 1 does not designate a committed repository policy.

The runs share Sam's UK session `ses-5HVM25X3A6Y0B5JM8KSEA9X5TB` and image digest `sha256:1004859df8e5e46b6ef060b32a0fe30a991a1b7e861ac3519eee8d41250dba08`. The session continues into the longer trial. Training weights, metadata, episode JSONL, curves and logs are downloaded under `outputs/rl-place-penalty/{p0,p025,p1}/`; full-stack results, logs and archives are in each folder's `eval/`. All downloaded artifacts match Antioch SHA256 values.

| Penalty | Eval MCAPs | Images | Archive SHA256 |
|---|---|---|---|
| 0 | 97 | 388 | `1b7b7e48e5200c28ccdd4cd3dd120e37dbefbe9d3ab13e3abd6d3040ba08da2c` |
| 0.25 | 102 | 408 | `19916c02c10e0184a4838d31da1275450a1c5c4edec69de0ef2623bd15a6b406` |
| 1 | 100 | 400 | `66e1397bd24bb4c8555b4d938c05c756c1b6221b4e7a72772c2d8c458061bb65` |
