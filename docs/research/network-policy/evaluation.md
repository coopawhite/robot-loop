# Network policy evaluation

**Verdict: drop the current network as a deployment candidate.** With look noise modeled after the real arm, v0 completed 22/30 (55.6–85.8%) towers and the look-trained network completed 2/30 (1.8–21.3%) on the same 30 simulated cycles. Both placed the first brick in 30/30 (88.6–100.0%) attempts. The difference appeared higher up.

## Matched full-arm simulation

Each run starts each policy from the same layout and camera error for a given cycle. Cells show successes / trials and two-sided 95% Wilson intervals. Full-tower trials are cycles. Level trials are attempted stack steps, including retries, so these intervals are descriptive and may understate uncertainty from within-cycle dependence. Upper-level rates are conditional on reaching and attempting the level. A dash means no attempts.

| Camera and seed | Policy | Full tower | L0 | L1 | L2 | L3 |
|---|---|---|---|---|---|---|
| Servo, seed 7 | v0 table | 0/30 (0.0–11.4%) | 9/49 (10.0–31.4%) | 2/14 (4.0–39.9%) | 1/2 (9.5–90.5%) | 0/1 (0.0–79.3%) |
| Servo, seed 7 | v4 network | 3/30 (3.5–25.6%) | 27/30 (74.4–96.5%) | 12/34 (21.5–52.1%) | 5/13 (17.7–64.5%) | 3/5 (23.1–88.2%) |
| Servo, seed 7 | v8 network | 0/30 (0.0–11.4%) | 28/30 (78.7–98.2%) | 5/28 (7.9–35.6%) | 1/5 (3.6–62.4%) | 0/1 (0.0–79.3%) |
| Servo, seed 11 | v0 table | 0/20 (0.0–16.1%) | 3/38 (2.7–20.8%) | 0/8 (0.0–32.4%) | — | — |
| Servo, seed 11 | v4 network | 1/20 (0.9–23.6%) | 19/20 (76.4–99.1%) | 5/27 (8.2–36.7%) | 2/5 (11.8–76.9%) | 1/2 (9.5–90.5%) |
| Servo, seed 11 | v8 network | 0/20 (0.0–16.1%) | 20/20 (83.9–100.0%) | 6/20 (14.5–51.9%) | 1/6 (3.0–56.4%) | 0/1 (0.0–79.3%) |
| Servo, seed 11 | v9 table | 0/20 (0.0–16.1%) | 0/60 (0.0–6.0%) | — | — | — |
| Look, seed 7 | v0 table | 22/30 (55.6–85.8%) | 30/30 (88.6–100.0%) | 26/30 (70.3–94.7%) | 24/26 (75.9–97.9%) | 22/24 (74.2–97.7%) |
| Look, seed 7 | look-trained network | 2/30 (1.8–21.3%) | 30/30 (88.6–100.0%) | 16/30 (36.1–69.8%) | 3/16 (6.6–43.0%) | 2/3 (20.8–93.9%) |

- [Servo, seed 7](https://console.antioch.com/scenarios/7ff44c2762fd43699e4ea0757347b612?org_id=org_HnzN6KJUhcYpReO2)
- [Servo, seed 11](https://console.antioch.com/scenarios/30ce6114284f4e2bbb3a583843e41fd0?org_id=org_HnzN6KJUhcYpReO2)
- [Look, seed 7](https://console.antioch.com/scenarios/16f0c1db996544c1a58170e4c1297bf0?org_id=org_HnzN6KJUhcYpReO2)

The servo regime injects an 8–12 mm directional bias. The v9 table was fitted to the different fixed bias in the seed-7 batch scenario, so its result here measures transfer to the servo regime. The latest table, v10, has no matched result in this report. The look-trained network's held-out one-step test also regressed, from 271/300 (86.5–93.2%) with v0 to 179/300 (54.0–65.1%). This evaluation reused recorded experiments and stopped early on the look-camera regression. Larger training sets, wider bias ranges and a success head remain untested here. [Look-camera training record](https://console.antioch.com/scenarios/a02f5989bc2e46d1af6309cc81c380e6?org_id=org_HnzN6KJUhcYpReO2)

## Transfer to hardware

The live look pipeline's modeled error is about 1.3 mm, whereas servo-trained policies learn to cancel a larger directional offset. The network observes the source object's type, planar position and orientation, plus stack level for placement. Its placement observation has no measured pose of the receiving brick, grip offset, or seating feedback. Simulated suction and stud contact also differ from physical seating.

Keep v0 for the arm. Before any future candidate, Alastair should verify held-out real residuals by object and pose, suction seal and seating outcomes. Use real attempts to fit any residual correction against the observed receiving pose and distinguish lift from seating labels. If a success head is later evaluated, count abstentions as incomplete cycles and report coverage alongside completion. The current experiment used recorded simulation results only.

## Checkpoint audit and held-out alignment probe

The 22/30 versus 2/30 look result applies specifically to the seed-4 look-trained artifact from training run `a02f5989`, loaded as `policies/rl-look-seed4/v1.json` in evaluation `16f0c1db`. The committed v4 and v8 came from servo training runs `d23a3c34` and `bfdb47fa`. Their historical full-tower measurements above used servo bias. In those records `json_v4` denotes the v4 network because the table-list loader dispatches network metadata to the checkpoint loader.

Run `PYTHONPATH=. uv run python docs/research/network-policy/probe.py` from the branch root with PyTorch installed. A fixed half-strength ablation scales the final pick layer of v8 by one half before action bounding. The place head retains its weights. Each camera regime uses the same 256 held-out source layouts, seeds 157000–157255, and every policy receives identical observations within a regime. The metric is corrected XY within a diagnostic 5 mm radius. It omits suction, orientation-dependent grip, retries and seating. Counts and 95% Wilson intervals follow.

| Camera | v0 | v4 | v8 | v10 | Half-pick v8 |
|---|---|---|---|---|---|
| Look | 256/256 (98.5–100.0%) | 19/256 (4.8–11.3%) | 2/256 (0.2–2.8%) | 25/256 (6.7–14.0%) | 107/256 (35.9–47.9%) |
| Servo | 1/256 (0.1–2.2%) | 96/256 (31.8–43.6%) | 116/256 (39.3–51.4%) | 0/256 (0.0–1.5%) | 87/256 (28.5–40.0%) |

Half strength improves alignment over v8 under look noise and loses alignment under servo bias. These paired inputs establish a trade-off in XY accuracy. Stack completion requires the following full simulation.

After the coordinator grants a slot, stage the derived checkpoint locally with the probe's `--stage` option. From the same checkout, run the following once per camera regime, setting SESSION_ID to the allocated session. Each row evaluates v0, table v10, networks v4 and v8, and the half-pick variant on the same cycle seeds. Read `stack_rate`, `stack_runs` and the `stack@` entries of `placed_by_level` per policy. Report Wilson intervals per regime and retain the artifacts for cycle-paired analysis. No simulator job has been submitted for this probe.

```bash
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/network-policy/probe.py --stage
UV_FROZEN=1 uv run antioch scenario run rl_stack_eval --rows '[{"seed":157,"cycles":30,"camera":"look","policy":"sim/issue157/half.json","tables":"policies/v10.json,policies/v4.json,policies/v8.json"}]' --no-stream --timeout 75m --session "$SESSION_ID"
UV_FROZEN=1 uv run antioch scenario run rl_stack_eval --rows '[{"seed":157,"cycles":30,"camera":"servo","policy":"sim/issue157/half.json","tables":"policies/v10.json,policies/v4.json,policies/v8.json"}]' --no-stream --timeout 75m --session "$SESSION_ID"
```
