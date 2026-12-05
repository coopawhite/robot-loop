# Recovery matched to the failure

Does routing a failed step to a specific recovery complete more stacks and require fewer resets? On 192 paired synthetic layouts using the v0 policy, bounded recovery completed 22 additional stacks and avoided 14 reset requests. All 14 avoided resets came from a scripted re-seat response. The verdict remains **pitch-slide only** pending native simulator evidence.

## Local results

| Metric | Current retries | Failure-specific retries |
|---|---:|---:|
| Full stacks | 41/192, 21.4% [16.1%, 27.7%] | 63/192, 32.8% [26.6%, 39.7%] |
| First-try full stacks | 18/192, 9.4% [6.0%, 14.3%] | 18/192, 9.4% [6.0%, 14.3%] |
| Reset requests per 100 cycles | 151/192, 78.6 [72.3, 83.9] | 137/192, 71.4 [64.6, 77.3] |

Intervals are 95% Wilson and describe the chosen synthetic fault mixture. Of 192 pairs, 22 switched to a completed stack (11.5%, 95% interval 7.7–16.7%) and 14 avoided a reset (7.3%, 4.4–11.9%). No pair lost a stack or added a reset (0/192 each, 0–2.0%).

| Fixture | Pairs | Full stacks, baseline → candidate | Resets, baseline → candidate |
|---|---:|---:|---:|
| Clean | 18 | 18 → 18 | 0 → 0 |
| Pick bias | 24 | 0 → 8 | 24 → 24 |
| Recoverable drop | 23 | 23 → 23 | 0 → 0 |
| Scripted aligned re-seat | 14 | 0 → 14 | 14 → 0 |
| Misaligned top | 26 | 0 → 0 | 26 → 26 |
| Tower displaced | 33 | 0 → 0 | 33 → 33 |
| Move rejected | 29 | 0 → 0 | 29 → 29 |
| Persistent missed lift | 25 | 0 → 0 | 25 → 25 |

The eight extra stacks in the bias fixture still requested an ordinary unstack reset. Those stacks demonstrate recovery of the build phase only. The 26 misaligned, 33 displaced and 29 rejected cases stopped before a recovery move (88/88 conditional stops, 95% interval 95.8–100%). All 25 persistent misses stopped at the two-retry limit (25/25, 86.7–100%). The unit tests also exercise an unconfirmed empty tool and a tower mismatch before any episode.

## Reproduce

```bash
UV_FROZEN=1 uv run python -m sim.recovery_trace --cycles 192 --seed 151 --output /tmp/recovery-151-traces.json
```

`sim/recovery_trace.py` uses the in-memory fake world and no network or camera devices. Each cycle draws a fault family uniformly and scatters a fixed set of blocks with a separate cycle seed. Both arms load `policies/v0.json`, receive the same layout and fault, and use no exploration. The baseline is the current three-failure loop. The candidate has at most two retries per stack step and both arms use baseline unstack. Any stop in either phase marks one requested reset, including a zero-episode cycle. The JSON records paired counts, per-fixture Wilson intervals and the complete episode traces. Episode IDs and timestamps vary across reproductions.

The candidate covers offset pick retries on opposite sides of the original correction, a fresh observation after a drop and a guarded empty-tool re-seat when the simulated body supports contact. The re-seat fixture deliberately accepts a fresh vertical approach on an aligned top. Its effect establishes control flow through that capability, while contact efficacy is still unmeasured. The historical v0 run `49579701408e49c68d2482a422583665` completed 0/30 under an earlier calibration (95% Wilson interval 0–11.4%). See the [simulation run log](../../sim-runs.md).

## Native simulator and arm gates

The invocation in [sim/AGENTS.md](../../../sim/AGENTS.md#paired-recovery-benchmark) has been collected locally and awaits the coordinating chat's session slot. Run the eight-pair smoke at seed 7, then collect at least 60 pairs across multiple seeds in repeated batches sized from observed runtime. Keep the episode artifact and compare the paired completion and reset proportions. The current Isaac model disables arm-to-brick contact and does not inject mid-carry drops, so it can measure pick recovery and observed stops. To evaluate the full candidate, add a validated empty-tool seating contact capability with bounded travel and a calibrated force limit, and use a controlled drop fixture if natural drops remain absent.

Before an attended arm trial Alastair would need to verify failure-label accuracy, positive empty and vacuum-off confirmation, tower stability, and clearance and force limits around the seating approach. The benchmark is gated to simulated stacking.
