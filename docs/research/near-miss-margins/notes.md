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
