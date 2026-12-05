# Placement penalty experiment

Refs #54. Under `camera=look`, the seed-4 network placed 179/300 test steps against v0's 271/300 (`a02f5989`), then built 2/30 towers against 22/30 (`16f0c1db`). Observed-brick targeting did not improve either policy in the matched #139 experiment.

## Hypothesis

A cost for unnecessary applied place displacement reduces drift when there is no systematic camera bias to cancel. The cost is `(dx² + dy²) / 100`, using bounded applied millimetres; pick and angle corrections are unchanged. The learner receives task reward minus the coefficient times this cost. Raw task reward, cost, placement outcomes and full-tower completion remain separate measurements.

The experiment also seeds PyTorch before constructing the default network. Every coefficient therefore starts from identical weights and sampling state for a given seed. The zero-penalty control uses this same initialization change.

## Short screen

Run three fresh policies, with coefficients 0, 0.25 and 1, on one warm session. Each gets 640 episodes, batch 64, seed 4, `camera=look` and 100 test episodes per policy. Preserve each run's artifacts separately; artifact version 1 is not a repository policy version.

```bash
UV_FROZEN=1 uv run antioch scenario run rl_train --set episodes=640 --set batch=64 --set test=100 --set seed=4 --set camera=look --set place_penalty=0,0.25,1 --timeout 20m --no-stream --session SESSION_ID
```

After each run, inspect execution errors, unpenalized test placement and per-level failures, raw task reward and applied place cost. A failed improvement check is a measured negative result, not an execution failure. Do not rank different coefficients by penalized reward.

Evaluate each completed network against v0 over 10 full-stack cycles with `camera=look`, seed 7 and speed 5, preserving the same source revision. These small samples screen candidates, not establish reliability.

## Advancement

Prefer a penalty candidate only if its observed tower completion exceeds the zero-penalty control and its placement cost falls. A gain of at least two towers out of ten merits a fresh 3000-episode run at the same coefficient, followed by 30-cycle evaluations on seed 7 and held-out seed 11. A smaller difference needs replication before spending on longer training. Report sample sizes and Wilson intervals, and retain every negative result. If the penalty screen shows no promising candidate, review per-level errors before choosing a different observation or reward hypothesis.

Run IDs, source commits and results go on #54 and into `docs/rl-runs.md`. The code remains experimental until reviewed; simulation policy files are not promoted to the real arm.
