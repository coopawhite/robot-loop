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

**Verdict: pitch-slide only.** The Antioch definition collected locally. The account's session was occupied, so Isaac physics remains unverified. Recovery needs a paired run against the implementation from #151. Before a physical recovery trial, Alastair must check seal loss versus offset, dropout handling, and controller motion state after a timeout under the repository's attended test procedure.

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
