# Honest nines

Can the existing stack runs support a reliability claim or a policy promotion? They support a pitch panel with observed completion rates and uncertainty. The runs lack the matched layouts and independent holdout needed to validate a promotion gate. Verdict **pitch-slide only**.

## Pitch panel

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

Freeze independent holdout layouts, including nuisance settings, before evaluation. Run both policies on each layout with a fresh reset before each run. Randomize which policy goes first per pair. Use task completion as the binary outcome and keep ties in the completion-rate denominators. Among discordant pairs, test the candidate win probability against 0.5. One simple sequential design uses up to eight predeclared looks, an exact one-sided binomial lower bound at each look with alpha 0.05/8, and promotion only when that lower bound exceeds 0.5. The union bound covers false promotion across looks for one predeclared candidate. This is a proposed design inspired by the sequential policy-comparison problem. [Snyder et al., RSS 2025](https://arxiv.org/abs/2503.10966)

At one fixed look with zero failures, the exact one-sided 95% upper failure bound is 1 − 0.05^(1/n), approximately 3/n. At least 29, 299 and 2,995 independent failure-free full-task trials are required for 90%, 99% and 99.9%, respectively. The rule-of-three round figures are 30, 300 and 3,000. Set the sample size in advance for that claim.

The Antioch session had an active run when checked. This report uses existing runs. Before a hardware evaluation, Alastair must verify that both policy arms can safely start from the same approved layouts, the start and stage events are observable, and the hardware completion judge agrees with the physical seat check.
