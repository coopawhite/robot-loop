# Can the paired evaluator compare different robot tasks?

Yes. The runner gives both policies the same case and accepts full-task success, failure or unknown from a task-supplied observer. Neither the runner nor the gate interprets tower levels, grips, sorting zones or navigation.

| Task and evidence source | Baseline, full task (95% Wilson) | Candidate, full task (95% Wilson) | Paired verdict |
|---|---:|---:|---|
| Stacking, fresh loopback fake-arm run | 0/16 [0–19.4%] | 16/16 [80.6–100%] | Promote at 8 pairs, 8 wins to 0, adjusted bounds 57.8–100% |
| Four-brick colour sorting, replay with injected camera bias | 5/120 [1.8–9.4%] | 120/120 [96.9–100%] | Promote at 120 pairs, 115 wins to 0, adjusted bounds 96.8–100% |
| Four-brick colour sorting, replay without fixed bias | 120/120 [96.9–100%] | 9/120 [4.0–13.6%] | Reject at 120 pairs, 0 wins to 111, adjusted bounds 0–3.3% |
| Inspection sortie, synthetic traces | 4/16 [10.2–49.5%] | 12/16 [50.5–89.8%] | Promote at 16 pairs, 9 wins to 1, adjusted bounds 50.9–99.9% |

Stacking supplied the whole-tower verdict and optional checkpoint observations. Sorting required agreement between the archived final camera and released world verdicts for all four brick footprints. The source ran the policies in separate blocks, and replay preserves that limitation. A synthetic sortie required both zones to be inspected, a return to dock and a minimum energy reserve. Its first look had five wins and zero losses, with a lower bound of 41.6%, so it continued to the second look.

The sorting replay verifies the original protocol, trained policy and cycle-file hashes against the pinned source revision. It checks preregistered holdout coverage and verifies each candidate's recorded scatter against the baseline scatter. The manifest binds the task, success definition, source, policy identities and planned looks. Tests check rejection of swapped arms, mismatched setups and edited verdicts. The gate abstains on an incomplete planned look, an unplanned case or a duplicate case. An independent hash anchors the manifest against replacement.

The evaluation contract transfers across tasks. Each task has its own policy and success signal. The sorting candidate's regression when the fixed bias was removed shows the limit of its learned correction. The inspection outcomes were constructed to exercise endpoint semantics. The fresh stacking run used the local fake controller and optical model. No results establish physical robot reliability.

## Replay

Set `SORT_DIR` to the `docs/research/colour-sort` directory at commit `38e8535428f7d76a6df50d3d2aadc050582aeabf`. Run from the repository root.

```sh
PYTHONPATH=. uv run python docs/research/honest-nines/transfer.py --sort-dir "$SORT_DIR" --out outputs/honest-nines/transfer
uv run python -m robot_loop.cmd.paired_eval --read outputs/honest-nines/transfer/sort-control.json
uv run python -m robot_loop.cmd.paired_eval --seed 152 --out outputs/honest-nines/transfer/stack.json
```

Supply `--expect-manifest SHA256` to replay against a saved plan digest. Earlier stack evidence without a bound manifest remains readable for descriptive counts and abstains at the gate.

## Frozen task candidates

The stack command accepts a versioned correction table and records its SHA-256. It fits only in the default calibration experiment. The teaching replay verifies the published protocol, the compressed trial log and each task's frozen value table. A table's identity includes the task and artifact digest, so the reach and sorting policies remain distinct even though both came from the same code revision.

| Candidate and condition | Baseline full task (95% Wilson) | Candidate full task (95% Wilson) | Experimental result |
|---|---:|---:|---|
| Stack v10 on the loopback fake fixture | 0/16 [0–19.4%] | 0/16 [0–19.4%] | Abstain, 16 ties |
| Sorting value table, nominal replay | 33/200 [12.0–22.3%] | 200/200 [98.1–100%] | 167–0 discordances, bounds 97.8–100% |
| Sorting value table, shifted replay | 3/200 [0.5–4.3%] | 12/200 [3.5–10.2%] | 9–0 discordances, bounds 66.4–100% |
| Reach-and-hold value table, nominal replay | 12/200 [3.5–10.2%] | 20/200 [6.6–14.9%] | Abstain, 20–12 discordances, bounds 43.7–78.9% |
| Reach-and-hold value table, shifted replay | 6/200 [1.4–6.4%] | 126/200 [56.1–69.4%] | 122–2 discordances, bounds 94.3–99.8% |

The sort and reach tables are independently fitted research artifacts from [task teaching PR #203](https://github.com/coopawhite/robot-loop/pull/203). Nominal sorting and shifted reach show improvements within their recorded conditions. Shifted sorting still completed just 12 tasks in 200. A paired improvement alone cannot establish an absolute reliability requirement.

Set `TEACHING_DIR` to the study directory at revision `3fc9b56258f7219901cbbb07d9d2c2fca0c12079`. Compare and read back frozen candidates from the repository root.

```sh
uv run python -m robot_loop.cmd.paired_eval --candidate-policy policies/v10.json --out outputs/honest-nines/stack-v10.json
PYTHONPATH=. uv run python docs/research/honest-nines/transfer.py --teaching-dir "$TEACHING_DIR" --out outputs/honest-nines/transfer
uv run python -m robot_loop.cmd.paired_eval --read outputs/honest-nines/transfer/teaching-reach-nominal.json
```
