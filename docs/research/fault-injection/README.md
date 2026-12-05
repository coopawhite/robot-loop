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

**Verdict: pitch-slide only.** The Antioch definition collected locally. The account's session was occupied, so Isaac physics remains unverified. Recovery needs a paired run against the implementation from #151. Before a physical recovery trial, Alastair must check seal loss versus offset, dropout handling, and controller motion state after a timeout under the repository's attended test procedure.
