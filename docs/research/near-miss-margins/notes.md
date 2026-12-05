# Near-miss margins

Can placement margins provide early warning of a failed stack step? In two archived Antioch runs, fewer than 6% of all failed steps immediately followed a recorded placement near miss. The verdict is **pitch-slide only**. An active Antioch job occupied the account's session, so the margin-aware learner comparison stopped at retrospective screening.

Both exploratory runs used seed 7 and ran 60 stacks each. The v1 run used the existing table learner, and its training included the v0 run. The block catalog changed between runs. These are descriptive comparisons on the same nominal seed, with no held-out or paired policy effect estimate. Neither run completed a stack (0/60 each, 95% Wilson interval 0–6.0%). Step-level intervals below are nominal Wilson intervals and do not account for within-stack dependence.

| Metric | v0, run eb372cac | v1, run 0a23fef9 |
|---|---:|---:|
| Failed steps | 130/150, 86.7% [80.3%, 91.2%] | 90/107, 84.1% [76.0%, 89.8%] |
| Near misses among placements | 6/20, 30.0% [14.5%, 51.9%] | 5/17, 29.4% [13.3%, 53.1%] |
| Failed steps immediately after a near miss | 6/130, 4.6% [2.1%, 9.7%] | 5/90, 5.6% [2.4%, 12.4%] |
| Same, among failures with an immediately preceding placement | 6/19, 31.6% [15.4%, 54.0%] | 5/17, 29.4% [13.3%, 53.1%] |

Normalize each absolute residual by its tolerance and subtract the largest ratio from one. This gives the fraction of tolerance remaining for the tightest constraint. The stack example uses 10 mm for horizontal displacement and 5 mm for absolute height error. A placed step with less than 20% remaining counts as a near miss. Match the closest judged block of the same kind and colour, and join consecutive steps within each stack by timestamp. The reconstructed judge reproduced 257/257 recorded outcomes (95% Wilson interval 98.5–100%).

| Policy | Kind and level | Observed margin range | Near misses with 95% Wilson interval |
|---|---|---:|---:|
| v0 | khaki tall 2×4 at level 0 | 0.4–74.2% | 6/17, 35.3% [17.3%, 58.7%] |
| v0 | khaki tall 2×4 at level 1 | 25.9–57.1% | 0/3, 0.0% [0.0%, 56.2%] |
| v1 | khaki tall 2×4 at level 0 | 0.2–84.0% | 5/17, 29.4% [13.3%, 53.1%] |

Run from the repository root using the historical block catalog for each run.

```sh
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/near-miss-margins/measure.py \
  80603f9:runs/sim/eb372cacf90c449f8aeb35978a550ee9.jsonl \
  1c3af6f:runs/sim/0a23fef92e234e74b406afbf8914357c.jsonl
```

The archived rows support judge-margin replay. They do not capture the actual cup contact position needed to verify cup-room margins. Episode and pipeline instrumentation and the learner were outside this stopped experiment. A hardware decision requires a held-out simulation comparison and Alastair's attended verification of the camera height residual against known seated and unseated bricks and of the suction boundary against actual pickup outcomes.

## Historical brick-specific experiment

The in-memory fake world completed **94 additional two-step stacks per 2,000 trials** at 2 mm camera noise when near-miss placements received double weight. At 0.5 mm camera noise both learned policies completed every trial. The 20% threshold and double weight are retired as proposed solutions. The following results are historical.

Both learners used the same 1,470 exploratory steps from 1,200 v0 training stacks (seeds 0–1199, 2 mm per-axis Gaussian observation noise and uniform pick exploration of ±8 mm per axis). The current learner uses equal weights within this single-source dataset. The candidate doubles the weight of successful placements whose measured remaining tolerance is below 20%. It preserves the learned pick policy, press rule and all other weights. Both policies pass through the production JSON serializer before evaluation. The three arms share held-out layouts and camera draws within each observation phase. The first block starts at y=230 mm and the second at y=400 mm to keep the sources outside the stack. The test ends at the first failed step or after two placed steps. Seeds 10000–11999 use 0.5 mm per-axis noise, and seeds 12000–13999 use 2 mm. Both regimes use the fake world's measured-bias approximation. Pick targets use the fake world's observations, selected using the known source position so block selection is outside the experiment.

| Noise SD | v0 completed | Current learner completed | Margin-weighted completed |
|---|---:|---:|---:|
| 0.5 mm | 0/2000, 0.0% [0.0%, 0.2%] | 2000/2000, 100% [99.8%, 100%] | 2000/2000, 100% [99.8%, 100%] |
| 2 mm | 163/2000, 8.2% [7.0%, 9.4%] | 1524/2000, 76.2% [74.3%, 78.0%] | 1618/2000, 80.9% [79.1%, 82.6%] |

At 2 mm noise, 94/2000 pairs completed only with the candidate (4.7%, Wilson 95% CI 3.9–5.7%) and 0/2000 completed only with the current learner (0–0.2%). The candidate won 94/94 discordant pairs (Wilson 95% CI 96.1–100%). At 0.5 mm there were 0/2000 in either direction (0–0.2% each).

With the current learner at 2 mm, step two failed after 34/510 first-step near misses (6.7%, 95% CI 4.8–9.2%) and 108/1156 other successful first steps (9.3%, 7.8–11.2%). The candidate showed 23/478 (4.8%, 3.2–7.1%) versus 83/1246 (6.7%, 5.4–8.2%). A near miss did not act as a positive warning signal here. These margins use the noisy post-placement observation. Separately, the pick command's distance from simulated truth estimates remaining clearance in the fake world's circular pickup model. It was outside the modeled radius on 1834/1837 v0 failures at 2 mm (99.8%, 99.5–99.9%), 0/476 current learner failures (0–0.8%), and 0/382 candidate failures (0–1.0%). That estimate uses the same radius as the fake-world pickup rule and provides no independent evidence about suction contact.

The fake world uses a broad support radius and has no stud contact dynamics. Only levels 0 and 1 receive local training. The v0 failures reflect this particular bias and layout, and the candidate's gain applies to this fake-world experiment. No episode or pipeline fields changed.

```sh
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/near-miss-margins/local_trial.py
```

## Optional graded teaching feedback

**Verdict: pitch-slide only.** Optional task feedback improved binary success on both synthetic tasks at a fixed episode budget. Keep the teaching hypothesis and retire the brick threshold, weight multiplier and their queued simulator check.

| Task | Binary training | Optional graded training | Paired change, 95% CI |
|---|---:|---:|---:|
| Servo docking | 11,735/48,000 (24.45%) | 13,752/48,000 (28.65%) | +4.20 pp [+2.95, +5.50] |
| Mobile route selection | 26,796/48,000 (55.83%) | 30,338/48,000 (63.20%) | +7.38 pp [+6.14, +8.72] |
| Missing feedback | 11,735/48,000 (24.45%) | 11,735/48,000 (24.45%) | 0 pp [0, 0] |
| Constant feedback | 11,735/48,000 (24.45%) | 11,735/48,000 (24.45%) | 0 pp [0, 0] |

Each task has six observations and five allowed actions. The docking fixture returns terminal alignment error and a binary tolerance check. The route fixture returns clearance, while success requires both positive clearance and arrival before the deadline. A high clearance can therefore still yield failure. Task code supplies observations, actions, binary outcomes and optional feedback. The learner sees no geometry, units, tolerance, deadlines or task identity. Both learners use the same tabular averaging and action order.

For each of 40 independent replications per task, both learners receive the same 60 logged training episodes, two repetitions for every observation-action pair. Both have access to one fixed 720-episode development log. The optional learner uses development **binary** success to choose between the binary policy, using grades to break ties in binary action scores, or ranking actions by average grade. No mode earns extra collection or sees holdout outcomes before selection. Equal development scores select binary. Missing or non-finite grades leave that observation's policy at binary. A constant grade contributes no tie-breaking information. The binary controls used the same outcomes as docking and selected binary in 40/40 replications each (95% Wilson CI 91.2–100%).

Each fixed holdout provides 1,200 matched case draws per replicate. Both policies see the same observation and disturbance, and each is scored on the binary outcome of its selected action. Docking yielded 3,304 candidate-only successes and 1,287 binary-only successes. Navigation yielded 4,469 and 927 respectively. Intervals in the table resample whole training/development/holdout replicates 5,000 times. They reflect sampling variation in these fixtures. A transfer claim would require independent task fixtures or robot simulations with new layouts or observations. These tasks share a balanced, tabular action log and held-out disturbances on known contexts. The study does not measure transfer to unseen maps, real suction, continuous actions, or feedback that is costly to collect.

The docking gate selected tie-breaking in 18/40 replications, grade-only in 12/40, and binary in 10/40. The route gate selected tie-breaking in 37/40 (95% Wilson CI 80.1–97.4%), binary in 3/40 (2.6–19.9%), and grade-only in 0/40 (0–8.8%). Binary development outcomes rejected the clearance-only ranking in every route replicate. No simulator job was submitted.

```sh
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/near-miss-margins/graded_trial.py
```

### Baselines and training budget

At 60 training episodes, fixed graded tie-breaking reached 13,198/48,000 in docking (27.50%, 95% CI 26.53–28.44%) and 30,181/48,000 in navigation (62.88%, 61.04–64.56%). Fixed grade-only ranking, with equal grades resolved by binary success, reached 13,561/48,000 (28.25%, 27.27–29.22%) and 5,295/48,000 (11.03%, 10.81–11.25%) respectively. The optional learner's point estimates were close to fixed tie-breaking on navigation. The large grade-only drop shows why the development gate matters when a task grade omits a success criterion. It does not establish an advantage over always using grades as tie-breakers.

| Shared training episodes per replicate | Docking gain, 95% CI | Navigation gain, 95% CI |
|---:|---:|---:|
| 30 | +7.25 pp [5.68, 8.81] | +3.99 pp [2.24, 5.92] |
| 60 | +4.20 pp [2.95, 5.50] | +7.38 pp [6.14, 8.72] |
| 120 | +4.26 pp [2.89, 5.70] | +4.31 pp [3.28, 5.42] |
| 240 | +2.75 pp [1.91, 3.62] | +1.74 pp [1.11, 2.46] |
| 480 | +1.41 pp [0.79, 2.07] | +0.60 pp [0.30, 0.96] |

Each cell uses the same 40 training replicates and 48,000 paired holdout evaluations. These are pointwise intervals on a sensitivity sweep with shared seeds. Missing and constant feedback left the binary policy unchanged in every replicate at each budget.

Use `graded_trial.py --training-repeats 1`, `2`, `4`, `8`, or `16` for the rows above.

The repository table learner uses pose truth and landing residuals where present. Its brick-specific comparison is preserved above. The synthetic experiment uses a binary tabular baseline, fixed graded rankings, and development-selected ranking on the same logged outcomes. It cannot compare the table learner on navigation because that learner consumes brick-specific episode fields.

Potential-based reward shaping provides policy-invariance conditions for sequential tasks. Here a single-step learner selects among policies on a separate binary outcome log. The navigation result illustrates the cost of optimizing a grade that omits a task requirement. [Ng, Harada and Russell, Policy Invariance Under Reward Transformations](https://people.eecs.berkeley.edu/~pabbeel/cs287-fa09/readings/NgHaradaRussell-shaping-ICML1999.pdf)

### Simulator validation prepared

`rl_feedback_eval` compares the existing graded network reward with a binary-only control. Both arms use identical initial weights, optimizer settings, episode budgets and case seeds. The development set picks a policy using placed counts, and a separate holdout reports both arms, v0 and paired wins and losses. The default run uses 512 training steps per arm, 96 development steps per arm and 192 holdout steps per policy. A local smoke test with the real PyTorch learner and a stand-in for Isaac passed equal-budget, matched-observation and artifact checks. Physics and outcome gains remain to be measured after the reserved Antioch slot is handed over.
