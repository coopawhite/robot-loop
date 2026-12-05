# Honest nines

Can fixed paired layouts support an honest promotion decision? On the held-out fake-arm test, the gate promoted a calibrated candidate and correctly abstained or rejected under controls. The archived Antioch runs still support descriptive intervals only. Verdict **ship the local evaluation tooling; keep the policy gate experimental pending the paired Antioch run**.

[Cross-task validation](transfer.md) covers sorting replay and synthetic inspection with the same gate.

## Held-out fake-arm result

The fake runs use seed 152. The trial controller runs on loopback and resets to the same park pose before each arm. Two brick-kind assignments supply eight development layouts and 32 labelled camera observations. Four different assignments supply 16 held-out layouts, with independently seeded noise and small pose perturbations. Each held-out reset gives both policy arms identical setup and noise seeds. The candidate is a shared linear camera correction fitted on development observations. The fake camera uses a synthetic (+8, −5) mm bias with the existing measured slope. The test intentionally gives the calibrated policy a correctable error.

| Control | v0 / baseline full stacks (95% Wilson) | Candidate full stacks (95% Wilson) | Paired decision |
|---|---:|---:|---|
| v0 vs calibrated | 0/16 [0–19.4%] | 16/16 [80.6–100%] | Promote at 8 pairs, 8–0 discordances, adjusted bounds 57.8–100% |
| v0 vs v0 | 0/16 [0–19.4%] | 0/16 [0–19.4%] | Abstain at 16 pairs, zero discordances, bounds 0–100% |
| Calibrated vs v0 | 16/16 [80.6–100%] | 0/16 [0–19.4%] | Reject at 8 pairs, 0–8 discordances, bounds 0–42.2% |
| Eighth candidate outcome removed from replay | 0/8 [0–32.4%] | 7/7 [64.6–100%] | Abstain before the first look, seven complete pairs |

The candidate also completed 16/16 without retry. At started levels, first-try pick was 4/20 [8.1–41.6%] for v0 and 64/64 [94.3–100%] for the candidate. Carry, place and seat each passed 4/4 [51.0–100%] for v0 and 64/64 [94.3–100%] for the candidate. Retry-inclusive checkpoint counts were the same. Stage intervals are descriptive because several levels occur within one stack. These comparisons establish local behavior for the fake optical and suction models. The share of discordant wins is the gate statistic and has a different denominator from the full-stack rate.

Run the controls and replay a saved report from the repository root:

```bash
for control in calibrated identical reversed; do
  uv run python -m robot_loop.cmd.paired_eval --seed 152 --control "$control" --out "outputs/honest-nines/$control.json"
done
uv run python -m robot_loop.cmd.paired_eval --read outputs/honest-nines/calibrated.json
```

For the missing-arm control, retain the plan and both planned looks, truncate trials to the first eight, and remove the eighth row's candidate result before replay. The runner observes all planned pairs to provide the reported marginal rates. The gate evaluates only the preregistered looks and reports the first crossing.

## Archived pitch panel

**Full-stack completion in simulation** · 95% Wilson intervals · the denominator is started stacks

| Policy and evaluation | Completed / started | Observed rate | 95% Wilson interval |
|---|---:|---:|---:|
| v0 · seed 7 · exploration | 0 / 60 | 0% | 0–6.0% |
| v1 · seed 7 · exploration | 0 / 60 | 0% | 0–6.0% |
| v0 · seed 7 · exploration off | 0 / 30 | 0% | 0–11.4% |
| v9 · seed 7 · exploration off | 15 / 60 | 25.0% | 15.8–37.2% |

The exploration rows are a retrospective same-seed comparison from the two [committed episode logs](../../../runs/sim/). The evaluation rows come from the [sim run log](../../sim-runs.md). v1 was trained on the v0 exploration batch. The v0 and v9 evaluations used different revisions and calibration, and v9 was tuned using seed-7 exploration data. The intervals describe these batches under a binomial model. Outcome-dependent resets can make successive trials dependent, so the intervals provide descriptive uncertainty for the observed counts.

## What the saved rows can measure

Group stack episodes by `stack_id` and level. Within each group, order episodes by `time`. Count a first-try pass when the earliest episode is `placed`. Count a with-retry pass when any episode is `placed`. Include each level once per stack that reached it. Count full completion when a stack places its top brick. Each cell gives passes / trials and a 95% Wilson interval.

| Level | v0 first try | v0 with retry | v1 first try | v1 with retry |
|---|---:|---:|---:|---:|
| 0 | 10/60 [9.3–28.0%] | 17/60 [18.5–40.8%] | 10/60 [9.3–28.0%] | 17/60 [18.5–40.8%] |
| 1 | 1/17 [1.0–27.0%] | 3/17 [6.2–41.0%] | 0/17 [0–18.4%] | 0/17 [0–18.4%] |
| 2 | 0/3 [0–56.1%] | 0/3 [0–56.1%] | — | — |
| 3 | — | — | — | — |

There were 36/150 v0 attempts labelled dropped (24.0%, 95% Wilson 17.9–31.4%) and 53/107 v1 attempts (49.5%, 40.2–58.9%). These attempt-level intervals also use a binomial model. All dropped rows have blank causes. The judge uses final images, where a lost block, a release outside the target and a block sitting too low can all produce the same label. The saved move snapshots record tool state at command boundaries. A carry × place split needs an observed release and landing, with an explicit unknown state when a checkpoint has no evidence.

For a future stage breakdown, give each started task and step a stable ID. Record pick after lift, carry at the target before release, place after release and seat after settling. For first-try rates, use the first attempt for each started step. For with-retry rates, use the furthest confirmed checkpoint reached across that step's allowed attempts. Condition each stage on reaching its predecessor. Their product is the fraction of started steps that seated. Report whole-task completion separately. Log task starts even when zero moves occur.

## What would qualify a promotion

The existing stack runner scatters when the policy encounters a failure and can retain the post-unstack scene on success. Exploration also consumes random draws per attempt. A common seed therefore supplies neither a stable layout identifier nor matching trials across policies.

The experiment freezes the layout and nuisance plan before evaluation. Both policies use a fresh reset and the policy order is randomized per pair. Ties count toward the eight- and sixteen-pair looks and contribute no discordant wins. Each look uses one exact binomial tail per direction with alpha 0.05/4, giving simultaneous 95% bounds under the independent binomial sign model. The gate promotes above 50% at the lower bound, rejects below 50% at the upper bound, and otherwise abstains. The local holdout covers four brick-kind assignments with perturbations, so generalization is limited to that controlled population. [Snyder et al., RSS 2025](https://arxiv.org/abs/2503.10966)

At one fixed look with zero failures, the exact one-sided 95% upper failure bound is 1 − 0.05^(1/n), approximately 3/n. At least 29, 299 and 2,995 independent failure-free full-task trials are required for 90%, 99% and 99.9%, respectively. The rule-of-three round figures are 30, 300 and 3,000. Set the sample size in advance for that claim.

Once the coordinator hands over a slot, run `uv run antioch scenario run lrmate_paired_eval --set seed=152152 --timeout 75m --no-stream --session SESSION_ID`. Download its `paired.json` artifact, replay the report, and verify 16 outcomes per policy, fresh resets and stage observation coverage. Scenario discovery was verified locally. Hardware evaluation still requires Alastair to verify repeatable approved layouts and agreement between the logged checkpoint events and the physical seat check.
