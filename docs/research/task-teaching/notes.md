# What transferred between sorting and reach-and-hold?

The same goal-conditioned tabular Q-learning loop learned which zone to choose for each brick and trained a separate acceleration policy for a moving point mass. Sorting reached 200/200 nominal completions. Nominal reach-and-hold reached only 20/200, with 20 paired gains and 12 losses against the fresh baseline. Reuse of the learning procedure was demonstrated on these two tasks. Reliable control across tasks or conditions remains unproven.

## Held-out measurements

Each cell uses 200 trial seeds. Percent intervals are 95% Wilson intervals for individual completion rates. Gains and losses count paired trials in which exactly one policy completed. Every run used zero retries and operator interventions.

| Task and condition | Empty table, complete (95% interval) | Trained table, complete (95% interval) | Paired gains / losses |
|---|---:|---:|---:|
| Sort, nominal | 33/200 (12.0–22.3%) | 200/200 (98.1–100%) | 167 / 0 |
| Sort, shifted camera | 3/200 (0.5–4.3%) | 12/200 (3.5–10.2%) | 9 / 0 |
| Reach, nominal gain | 12/200 (3.5–10.2%) | 20/200 (6.6–14.9%) | 20 / 12 |
| Reach, reduced gain | 6/200 (1.4–6.4%) | 126/200 (56.1–69.4%) | 122 / 2 |

Sorting requests randomized assignments of yellow and khaki to the two zones. The trained policy chose the correct destination on all 800 decisions per condition. The random baseline made 400 wrong choices in each. Both policies missed zero grips at nominal settings and 402 grips with the injected (+8,+6) mm offset. The action set gives the learner control over the destination only. Four successful grips were possible on just 12 shifted layouts, and the trained policy completed all 12. The earlier fixed-bias policy in PR #194 remains an experimental artifact. This experiment used zero pick correction throughout.

Reach-and-hold requests three consecutive samples within 2 mm and at speed at most 1 mm/tick. At nominal gain the trained policy exhausted the deadline without a verified hold 162 times and stopped early on 18 apparent holds that failed the true-state check. At gain 0.65 the corresponding counts were 43 and 31. The smaller actuator response helped this frozen table on these trials. The nominal result gives limited evidence for improvement. Reduced gain on one point-mass model gives no general performance guarantee for actuator shifts.

## What the teacher needs

| Interface | Sorting fixture | Reach-and-hold fixture |
|---|---|---|
| Goal | Which zone takes yellow, with khaki assigned the other | A continuous target position drawn per trial |
| Observation | Requested mapping, current colour and allocated slots in each zone | Signed target error in 2 mm bins, rounded velocity and observed dwell count |
| Allowed actions | Pick the presented brick and place in either zone with a free slot | Apply acceleration command −1, 0 or +1 for one tick |
| Transition and feedback | Existing seven-move pick/place primitive on the local fake table. +1 for observed placement in the requested zone and slot, otherwise −1 | Damped one-dimensional motion, noisy position and exact velocity sensing. Feedback is decrease in observed distance minus 0.1 times speed plus one for an observed hold tick |
| Stop condition | Four requested moves attempted | Three observed hold ticks or 30 ticks elapsed |
| Independent measurement | Fresh final observation and true released scene must both pass the complete rotated-footprint and inventory check | Check the last three true positions and velocities against the goal, independently of cumulative feedback |

The reusable [rollout](../../../robot_loop/application/teaching.py) calls observe(goal), actions() and act(goal, action). Observation reads must be repeatable until an action changes the state. Each active state must have at least one action. Tasks must terminate and supply bounded scalar feedback on the horizon. The table requires hashable discrete states and actions with enough repeated visits for estimates to be useful. Learning rate, discount, exploration, empty-table baseline, tie handling, training budgets and frozen evaluation path were identical. The baseline breaks action-value ties uniformly. It is an untrained comparator, with no expert controller in either task.

Only the goal, state representation, dynamics/action primitives, feedback and independent scoring change. Each task learned its own value table from scratch. The sorter already had colour labels, known CAD geometry, a predefined brick order per trial and a working pick/place primitive. The reach fixture already had a scalar dynamics model and a hand-designed progress signal. The experiment measures teaching at those action levels. It supplies no evidence for learning perception, grip correction, reward design, joint control or zero-shot policy transfer.

## Evidence and reproduction

The [protocol](protocol.md) predates the holdout. Training used seeds 0–1999 for each task, with 8,000 sorting steps and 40,952 reach ticks. The [sorting table](sorting-values.json) has 48 entries and the [reach table](reach-values.json) has 455. Evaluation used seeds 20000–20199, with the same start, sensor random stream and action tie seed for both policies per condition. Evaluation left tables frozen. All fixed seeds represent synthetic trials. The shifts and noise are experiment inputs.

From the repository root:

```sh
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/task-teaching/study.py runs/task-teaching
diff docs/research/task-teaching/summary.json runs/task-teaching/summary.json
UV_FROZEN=1 uv run pytest -q docs/research/task-teaching/test_teaching.py
```

A repeat run reproduced both learned tables, the [summary](summary.json) and all 1,600 [decompressed trial records](trials.jsonl.gz). The trial records include each sorting decision, grip and final scene, or each reach position, velocity, observed position and acceleration. The scorer tests check reversed goal mappings, a missing observation, and short, fast or falsely observed holds. All simulations ran locally.

## Candidate save, reload and replay

The package command now trains and evaluates both tasks through the same rollout used in the study. Each candidate carries a content-addressed revision, task, format, parent, training range, parameters and source hashes. Each evaluation is independently content-addressed and binds both policies, actual starting states and both conditions. The [evidence index](candidate-evidence.json) records the revisions and 200-pair results from separate train and evaluate processes. The old study still reproduces its two tables and 1,600 trial records.

The following POSIX shell example uses the normal local paths for a candidate trained from scratch and one continued from its parent.

```sh
candidate=$(UV_FROZEN=1 uv run python -m robot_loop.cmd.teach train --task sorting)
report=$(UV_FROZEN=1 uv run python -m robot_loop.cmd.teach evaluate --task sorting --candidate "$candidate")
child=$(UV_FROZEN=1 uv run python -m robot_loop.cmd.teach train --task sorting --base "$candidate" --episodes 100)
UV_FROZEN=1 uv run python -m robot_loop.cmd.teach evaluate --task sorting --candidate "$child"
reach=$(UV_FROZEN=1 uv run python -m robot_loop.cmd.teach train --task reach)
UV_FROZEN=1 uv run python -m robot_loop.cmd.teach evaluate --task reach --candidate "$reach"
```

Replay the pinned evidence through the evaluator from PR #182 when its modules are available, supplying the expected report SHA-256 from the original evaluation. Compatibility was exercised against commit 1b6dbb3d981b7f91d002c8b98f3e78bcb5ff53df.

```sh
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/task-teaching/replay_paired.py "$report" --sha256 EXPECTED_REPORT_SHA256 --out runs/teaching/paired
```

The experimental paired gate favoured sorting in both conditions even though shifted sorting completed only 12/200. For reach it abstained at nominal gain and favoured the candidate at reduced gain. All four comparisons use synthetic fixtures. No candidate was promoted.
