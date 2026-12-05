# Can a second observation avoid a manual reset?

A single extra read from the same pose cleared an injected one-frame empty view in the fake world. The baseline and candidate each paused on every cycle with persistent loss, a tower mismatch, or repeated step failures. **Verdict: pitch-slide only.**

| Case | v0 reset requests per 100 (Wilson 95%) | v0 + one extra read per 100 (Wilson 95%) |
| --- | ---: | ---: |
| No injected fault | 0 (0–3.7) | 0 (0–3.7) |
| First read empty | 100 (96.3–100) | 0 (0–3.7) |
| Every read empty | 100 (96.3–100) | 100 (96.3–100) |
| Unexpected block on the tower spot | 100 (96.3–100) | 100 (96.3–100) |
| Three failed steps with injected camera bias | 100 (96.3–100) | 100 (96.3–100) |

Each row uses the same 100 layout seeds (0–99) in both arms, with one fresh cycle per seed and identical v0 policy. The existing cycle loop calls a research callback on a pause. The callback counts a human reset request and ends that cycle. The table reports rates conditional on each injected case. The experiment does not estimate the mix of faults in service. The candidate reads again at most once per empty observation. The persistent and mismatch cases assert that neither version attempts any motion. The existing loop emits the same message for missing blocks and a mismatch, so the harness distinguishes them by the injected fault and retains the raw messages.

The in-process fake world models block visibility and suction. Its motion adapter returns arrival directly. The probe uses the shared stack loop and judge but exercises neither Isaac physics and rendered cameras nor controller transport. Antioch's sole session was occupied by another run. Pause frequencies there, partial-tower teardown, a second park pose and physical re-scattering remain unmeasured.

Before any arm trial, Alastair must verify in an attended test that a fresh read from the stationary pose can recover transient empty frames and that a persistent empty view, tower mismatch or ambiguous robot state pauses for the operator. A read of an empty scene differs from losing the sheet or camera feed, which uses the existing camera-loss path.

Run from the repository root.

```sh
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/fewer-manual-resets/evaluate.py
PYTHONPATH=. UV_FROZEN=1 uv run python -m doctest docs/research/fewer-manual-resets/evaluate.py
```

## Held-out fake-controller validation

The follow-up uses the vendor HTTP fake controller on loopback, `FakeBody`, the normal stack and unstack cycle, v0, and the existing calibrated pre-move limit check. The candidate enables one re-read at the planner. It requires an explicitly empty tool, uses the same pose, and passes the fresh observation through the standard planner and pre-move check. It does not wrap the judge's observations.

| Fixed mixture | v0 reset requests (95% Wilson) | With one re-read (95% Wilson) |
| --- | ---: | ---: |
| Lighter | 12/20, 60% (38.7–78.1%) | 7/20, 35% (18.1–56.7%) |
| Heavier | 16/20, 80% (58.4–91.9%) | 8/20, 40% (21.9–61.3%) |
| Combined | 28/40, 70% (54.6–81.9%) | 15/40, 37.5% (24.2–53.0%) |

The candidate avoided 13/40 paired reset requests (32.5%, 95% Wilson 20.1–48.0%) and added 0/40 (0–8.8%). False recoveries were 0/15 per variant (0–20.4%). Every reached hard-stop case sent zero moves after the fault. The candidate's 15 pauses were 5 persistent empty views, 2 stale towers, 2 unknown tool states, 2 holding indications, 2 lost sheets and 2 moves rejected by the calibrated guard before dispatch.

Median re-read overhead was 0.0331 ms (95% bootstrap 0.0170–0.0360 ms, n=24), measured from receipt of the empty view through completion of the additional read, including the tool-state check. The median elapsed difference on the 12 clean matched cycles was −11.8 ms (95% bootstrap −81.5 to 40.1 ms). The timing uses the fake body's in-memory sensing and excludes any live camera capture delay. The fixed mixtures support comparisons under the tested faults. Their reset percentages do not estimate field rates.

The fixed list in `sim/reset_study_cases.json` contains 40 seeds never used for the initial probe. The lighter and heavier mixtures have 20 cases each. Their clean/transient/persistent/control counts are 8/5/2/5 and 4/8/3/5. A fault starts either at the first planning read or after one judged placement. The first injected empty read does not consume observation noise. The pair shares the layout and observation seeds and alternates trial order by seed parity.

A reset request includes an explicit pause or loss of the sheet. A false recovery means the loop sent any move after a reached hard-stop fault, or silently returned success. The guarded controls cover a carried block, unknown tool state, loss of the sheet on the fresh read, a stale tower observation, and a fresh observation that makes the planner generate an out-of-bounds move. Persistent empty views also belong to the hard-stop denominator.

The raw measurements and summaries are in `fake-controller-results.json`. Reproduce the experiment from the repo root. The script opens its own ephemeral loopback port.

```sh
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/fewer-manual-resets/validate_fake.py > fake-controller-results.json
```

### Antioch handoff

Local scenario collection succeeds. The coordinating chat must assign the session slot after the current reservation and #154. From this worktree at the PR revision, then use the assigned session.

```sh
UV_FROZEN=1 uv run antioch scenario run lrmate_reset_study --no-stream --timeout 2h --session SESSION_ID
UV_FROZEN=1 uv run antioch scenario download RUN_ID --artifact reset-study.json -o outputs/reset-study
```

Review the paired JSON and the scenario checks before calling the sim result complete. Expect 40 paired rows per variant and 15 reached hard-stop controls per variant. Report unreached faults if earlier sim failures interrupt those controls. The Isaac study measures the normal physics and the simulator's noisy pose-derived observations. It does not validate live camera acquisition. No upload through `sync_sim` is needed.

The real-body state currently exposes tool pose but no confirmed payload state. Before any attended hardware trial, Alastair would need a reliable indication that the tool is empty, then verify a genuinely fresh frame from the stationary pose and the stop behavior for persistent loss or ambiguity. The experimental flag is disabled on the real path.
