# Can an LLM weight edit beat gradient retraining?

[Full-arm MuJoCo seating and tower follow-up](towers.md)
The first independent GPT-6.2-sol proposal scaled both lateral pick output rows and biases by 0.75. It scored 204/256 (79.7%, Wilson 95% CI 74.3–84.2%), gaining 95 grips and losing zero against unchanged v8. It lost 38 grips and gained zero against PPO on identical cases (−14.8 percentage points). The model received the same 64 development examples used by PPO, aggregate failures, editable rows and camera specification. This one proposal missed the equal-budget success criterion. Verdict: pitch-slide only. Replay locally with `PYTHONPATH=. python docs/research/llm-weight-edits/api_edit.py`. [Proposal](api_proposal.json) · [Per-seed outcomes](api_scores.json).

A single predefined weight edit reached 256/256 analytic grips (95% Wilson 98.5–100%), versus 242/256 for one ordinary PPO update (94.5%, 91.0–96.7%). Starting v8 scored 109/256 (42.6%, 36.7–48.7%). The zero-correction v0 control also reached 256/256. The edit removes the learned lateral pick correction for a camera distribution with zero mean error. Its gain over PPO was 14 paired wins and zero losses (+5.47 percentage points, exact two-sided McNemar p=0.000122). This proxy evaluates grip geometry only. Seating and complete towers remain untested.

Both arms loaded the same v8 bytes. One batch of 64 sampled v8 actions on development seeds 0–63 supplied the gradient update and failure counts. The edit was fixed from the camera specification without tuning. The 256 held-out seeds 10000–10255 were identical across all four arms. One update and one training seed limit the comparison. The subsequent independent API proposal is reported above. The proposal was authored in this chat.

Run from the repository root with PyTorch installed:

```bash
PYTHONPATH=. python docs/research/llm-weight-edits/probe.py
```

[Per-seed scores, proposal, checkpoint hash and failure counts](probe.json). To prepare an Antioch confirmation, add `--export-dir policies/probe159` to create fresh scratch checkpoints. After slot handoff, use the existing `rl_stack_eval` scenario with camera `look`, seed 159, policy `policies/probe159/edit.json`, and tables `policies/probe159/gradient.json`. It includes v0 automatically. The full-arm placement and tower verdicts remain open.

## Archived baselines

These are matched-seed comparisons of ordinary gradient-trained v8 against v0. The intervals are marginal Wilson 95% intervals. The run log supplies aggregate counts, so it does not support a paired interval for the change.

| Metric | v0 | v8 | Run |
|---|---|---|---|
| Fast simulator steps placed | 34/300, 11.3% (8.2–15.4%) | 145/300, 48.3% (42.7–54.0%) | [bfdb47fa, seed 3](../../rl-runs.md#training-runs) |
| Full towers built | 0/30, 0% (0–11.4%) | 0/30, 0% (0–11.4%) | [7ff44c27, seed 7](../../rl-runs.md#full-arm-evaluations) |

In the full-arm run, v8 ended 18/28 level-1 attempts as `not_seated` (64.3%, 95% CI 45.8–79.3%). This is the first cluster to investigate. It describes the outcome and does not establish that a correction is observable in the network inputs. [Run log](../../rl-runs.md#what-differs-between-runs)

## Experiment when a session is available

- Start both methods from the same `policies/v8.pt` checkpoint. On development seeds, give the editor named tensors, the observation/action contract and failure clusters with comparable successful examples. Budget every development episode used to collect examples or score a proposal against the editor's allowance. Give the gradient control the same episode budget.
- Accept numeric deltas against named tensors. Check keys, shapes and finiteness before applying them to a separate checkpoint. Log each serialized proposal, checkpoint hash, seed, episode count and development score. Freeze both candidates before opening held-out seeds.
- Score v0, unchanged v8 and both candidates on identical held-out seeds. Report placements and complete towers with counts and Wilson intervals, plus a paired interval for the editor's lift over retraining. Credit a win only if the paired interval clears zero on the primary metric. Use full tower completion for a shipping claim.
- Keep the checkpoint in simulation. If transfer is considered later, Alastair first checks the camera calibration and absence of the simulated servo bias, the commanded corrections against the cell's motion limits, and clearance in an attended T1 evaluation of a policy eligible under [the policy rules](../../../policies/AGENTS.md).

## Prior work

The MIT demo and WeightBench inform the editable checkpoint and independent scoring interface. The robot studies motivate targeted repairs when failures are visible to the policy. The tractor paper contributes a simulator-budget comparison, and the model-checking paper illustrates verification under an explicit environment model. The issue's mounted build-plan file was unavailable in this workspace. [MIT CSAIL](https://rikiyat.github.io/blog/weight-space-programming/) · [WeightBench](https://github.com/Aayush-Marasini/WeightBench) · [Lexical repair](https://arxiv.org/abs/2611.09376) · [Targeted action repair](https://arxiv.org/abs/2611.31715) · [Tractor guidance](https://arxiv.org/abs/2611.21958) · [Model checking](https://arxiv.org/abs/2611.11604)

**Verdict — pitch-slide only.** The figures above describe the opportunity and benchmark. Edited-policy performance remains unknown.
