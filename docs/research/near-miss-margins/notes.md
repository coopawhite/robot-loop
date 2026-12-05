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

## Held-out local experiment

The in-memory fake world completed **94 additional two-step stacks per 2,000 trials** at 2 mm camera noise when near-miss placements received double weight. At 0.5 mm camera noise both learned policies completed every trial. The verdict remains **pitch-slide only pending Antioch confirmation**.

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

### Queued Antioch transfer check

After the coordinator hands #153 a slot, export the exact replayed policy JSONs and run the existing paired scenario on seed 23. Twelve paired cycles exercise full-stack transfer and expose large regressions. They are a smoke check with coarse uncertainty for a local effect of 4.7 percentage points.

```sh
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/near-miss-margins/local_trial.py --export policies
UV_FROZEN=1 uv run antioch scenario run rl_stack_eval --rows '[{"seed":23,"cycles":12,"camera":"servo","policy":"untrained","tables":"policies/153-current.json,policies/153-margin.json"}]' --timeout 75m --no-stream --session SESSION_ID
```

Compare `json_v1` and `json_v2` within cycle, and report paired completion counts, discordances with Wilson intervals, per-level results and the fraction of failures immediately after a near miss. `version_0` provides a reference and `net_v-1` is incidental to the existing scenario. The scenario's global verdict checks the network against v0, so inspect the two table arms in the resulting artifacts. Verify cycle pairing from the ordered stack groups, including starts with missing steps, before drawing a conclusion. A larger confirmation requires a held-out cycle count chosen from observed discordance, plus a separate simulation-side capture of executed cup contact geometry if cup-room margins are still in scope. No simulator files have been uploaded and no job has been submitted for this check.
