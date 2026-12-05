# Recovery matched to the failure

Can failure-specific retries complete more stacks and request fewer human resets? The available runs identify seating as a candidate for recovery. The comparison stopped before implementation because the shared Antioch session was running another job when checked.

## Evidence

- Historical v0 with exploration off completed 0/30 stacks (0%, 95% Wilson interval 0–11.4%, seed 7, run `49579701408e49c68d2482a422583665`). It used an earlier calibration and cannot serve as the matched control. See the [simulation run log](../../sim-runs.md).
- In the historical v7 run with 5 mm exploration, `not_seated` accounted for 58/61 failed steps (95.1%, 95% Wilson interval 86.5–98.3%, seed 7, run `373367709fbb4fac833f240909ce86f2`). The interval describes step counts within this batch. Repeated steps within cycles may be dependent.
- Matched recovery evaluation had zero cycles per arm. Stack completion, resets per 100 cycles, and the treatment effect have no estimates or intervals.

## Evaluation design

Use the same v0 policy, simulator revision and cycle inputs in both arms. Run the existing stack loop for control and enable bounded, label-specific recovery for treatment. The current batch logs resets and reports stack rate, but it omits reset counts from structured results. Count reset callbacks per scheduled cycle and include cycles that stop before emitting a step. Generate matched starting scenes from cycle seeds and use a separate random stream for recovery. The current batch shares random state between exploration and reset, so the same initial seed can produce different later scenes.

Keep label-to-action dispatch in the domain and execute actions through body capabilities. Re-observe before trying a different bounded offset for `not_lifted`. Re-observe after `dropped` and resume only if the tower and next object still satisfy the step's preconditions. For `not_seated`, confirm the object is in place and the tool is empty before attempting a guarded re-seat. Stop and flag an inconsistent tower or an exhausted step budget. Persist `retry_of` and `recovery` with each retry so first-try and eventual completion can be reported. Report 95% Wilson intervals for each arm's per-cycle stack and reset proportions across matched seeds.

## Hardware gate and verdict

Pitch-slide only. The historical failure distribution motivates an experiment. Before any arm trial, Alastair would need to verify failure-label accuracy, positive empty-cup detection, tower stability, and the re-seat path's clearance and force/travel limits on the actual cell. The prototype needs simulation evidence first.
