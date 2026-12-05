# Fault injection baseline

The loopback fake controller ran v0 on 24 paired one-brick scenes per fault, using seeds 1–24. Each pair used the same initial block pose, target, and 6 mm camera bias. The faulted arm used a maximum event rate of 1. Camera bias added 12 mm along x. Intervals are 95% Wilson intervals.

| Fault | v0 placed | Faulted placed | Failure detected | Silent failure | Detected and recovered |
|---|---|---|---|---|---|
| Seal leak | 24/24 [86.2%, 100%] | 9/24 [21.2%, 57.3%] | 15/15 [79.6%, 100%] | 0/15 [0%, 20.4%] | 0/15 [0%, 20.4%] |
| Carry drop | 24/24 [86.2%, 100%] | 0/24 [0%, 13.8%] | 24/24 [86.2%, 100%] | 0/24 [0%, 13.8%] | 0/24 [0%, 13.8%] |
| Camera dropout | 24/24 [86.2%, 100%] | 0/24 [0%, 13.8%] | 24/24 [86.2%, 100%] | 0/24 [0%, 13.8%] | 0/24 [0%, 13.8%] |
| Move timeout | 24/24 [86.2%, 100%] | 0/24 [0%, 13.8%] | 24/24 [86.2%, 100%] | 0/24 [0%, 13.8%] | 0/24 [0%, 13.8%] |
| Camera bias | 24/24 [86.2%, 100%] | 0/24 [0%, 13.8%] | 24/24 [86.2%, 100%] | 0/24 [0%, 13.8%] | 0/24 [0%, 13.8%] |

The severity-weighted seal leak fired in 15/24 trials [42.7%, 78.8%]. Detection means the loop reported a failure or stopped on NoSheet when the independent pose oracle also failed after a successful matched control. Detection doesn't identify the fault's cause. The baseline runs one attempt with no retry. Camera dropout and move timeout at rate 1 interrupt the first observation or first command. The timeout precedes dispatch, so this study leaves the uncertain-motion timeout case unmeasured.

Run the same cases from the repo root in two terminals.

```bash
python3 vendor/lr_mate_starter/python/fake_robot.py --port 18054 --speed 500
```

```bash
UV_FROZEN=1 uv run python -m sim.fault_study --port 18054 --samples 24 --seed 1 > fault-study.json
```

The isolated-checkout rerun verified all 120 paired initial poses and targets and all 111 observed interventions. Carry drop changed the held state during a carry command. Seal leak left the cup empty at the grip command. The dropout raised NoSheet, the timeout stopped at the first command, and the bias shifted the policy's observed x by 12 mm. All matched controls stayed free of injection.

A local numerical preflight used the measured URDF and v0 move plan on seeds 1–24. At both 6 mm and 18 mm x bias, 24/24 nominal plans were fully reachable [86.2%, 100%]. The nominal grip predicate accepted 24/24 at 6 mm [86.2%, 100%] and 0/24 at 18 mm [0%, 13.8%]. This preflight isolates kinematics and the grip predicate from simulation physics.

**Verdict: pitch-slide only.** The Isaac grid below validates the simulated interventions and baseline detection. A comparison against #151 remains pending an executable candidate. Before a physical recovery trial, Alastair must check seal loss versus offset, dropout handling, and controller motion state after a timeout under the repository's attended test procedure.

## Paired recovery across two task adapters

The comparison accepts matched case records, an intervention with its action index and answer, task feedback and failure labels, final state, and an independent verdict. The adapter supplies the policy observation and move trace. A failure label stays in the record after a later action succeeds.

| Loopback task | Clean v0 | Timeout, stop | Same timeout, bounded retry | Detected and recovered |
|---|---|---|---|---|
| Build four-block stack | 8/8 [67.6%, 100%] | 0/8 [0%, 32.4%] | 8/8 [67.6%, 100%] | 8/8 [67.6%, 100%] |
| Move one block to a target | 8/8 [67.6%, 100%] | 0/8 [0%, 32.4%] | 8/8 [67.6%, 100%] | 8/8 [67.6%, 100%] |

All 8 pairs per task received the same first-command timeout [67.6%, 100%]. The stacking oracle checks the ordered kinds, positions and heights of all four blocks. Placement checks the destination pose. Placement retries once and stacking uses its existing failed-step retry path with a limit of two consecutive failures. The comparison can also score a learned candidate from the same cases. This candidate is a fixed rule, and the injected timeout aborts before motion. Success on uncertain-state timeouts, other faults, and other robots is unmeasured.

With the same loopback server running, record the observation, action and feedback traces.

```bash
UV_FROZEN=1 uv run python -m sim.paired_tasks --port 18054 --samples 8 --seed 1 > cross-task.json
```

## Antioch Isaac validation

All five runs passed their checks. Each run paired eight v0 controls with eight treated trials using seeds 1–8. All 40 pairs matched starting poses and targets. No controls recorded an injection. Downloaded episode records independently verified the observed effect of each intervention and reproduced the recorded scores. The move-timeout [smoke run](https://console.antioch.com/scenarios/a54ff9c654ce4126ad10e69c5976ee70) is separate from the grid.

| Fault and run | Injected | Control placed | Faulted placed | Detected | Silent failure | Detected and recovered |
|---|---|---|---|---|---|---|
| [Seal leak](https://console.antioch.com/scenarios/4b9c09e274764c1cbfec80131db88554) | 5/8 [30.6%, 86.3%] | 8/8 [67.6%, 100.0%] | 3/8 [13.7%, 69.4%] | 5/5 [56.6%, 100.0%] | 0/5 [0.0%, 43.4%] | 0/5 [0.0%, 43.4%] |
| [Carry drop](https://console.antioch.com/scenarios/92af068cff804375b10f5244fcd575e0) | 8/8 [67.6%, 100.0%] | 8/8 [67.6%, 100.0%] | 0/8 [0.0%, 32.4%] | 8/8 [67.6%, 100.0%] | 0/8 [0.0%, 32.4%] | 0/8 [0.0%, 32.4%] |
| [Camera dropout](https://console.antioch.com/scenarios/aad9ab9ec99746e284771dcbc1d35229) | 8/8 [67.6%, 100.0%] | 8/8 [67.6%, 100.0%] | 0/8 [0.0%, 32.4%] | 8/8 [67.6%, 100.0%] | 0/8 [0.0%, 32.4%] | 0/8 [0.0%, 32.4%] |
| [Move timeout](https://console.antioch.com/scenarios/96e30f189e4f40aa8d9fc6ece30a6058) | 8/8 [67.6%, 100.0%] | 8/8 [67.6%, 100.0%] | 0/8 [0.0%, 32.4%] | 8/8 [67.6%, 100.0%] | 0/8 [0.0%, 32.4%] | 0/8 [0.0%, 32.4%] |
| [Camera bias](https://console.antioch.com/scenarios/4a0a58fbf1fb4349887bee78b2342fb6) | 8/8 [67.6%, 100.0%] | 8/8 [67.6%, 100.0%] | 0/8 [0.0%, 32.4%] | 8/8 [67.6%, 100.0%] | 0/8 [0.0%, 32.4%] | 0/8 [0.0%, 32.4%] |

The cloud trials ran the single-attempt v0 baseline. The bounded-retry measurements above come from loopback. The fault model and the recovery rule are stress-test fixtures. The paired record and comparison can be reused when a different task adapter supplies observations, allowed actions and an independent success check.

Re-run the grid in an idle Antioch session. Use each linked run's `fault-study.json` artifact for the original paired episodes, including the injection draw and probability, final body state and verdict. The [verification summary](antioch-summary.json) records the artifact hashes and check results.

```bash
UV_FROZEN=1 uv run antioch scenario run lrmate_fault_study --set fault=seal_leak,carry_drop,camera_dropout,move_timeout,camera_bias --set samples=8 --set seed=1 --timeout 10m --no-stream --session SESSION_ID
```
