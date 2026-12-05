# Can robot-loop learn a four-brick colour sort?

Yes, within the biased local fake world. The sorting-only correction raised four-brick completion from 5/120 to 120/120 with the injected offset. The same policy fell from the baseline's 120/120 to 9/120 when the fixed offset was removed. Its benefit depended on the observation error present during training.

![Initial and final brick positions on held-out layout 1000](layout.png)

## Measured results

Each row uses the same 120 independently seeded layouts and camera-noise streams. Completion requires a fresh observation and a released world state that agree that all four entire brick footprints are in their designated zones, at plate height. The two verdicts agreed on every held-out cycle. Intervals are 95% Wilson intervals over cycles. A 120/120 run still allows a completion probability as low as 96.9% in this model.

| Injected XY bias | Policy | Four-brick completion (95% CI) | Missed grips / 480 | Step labels placed / not lifted / dropped |
|---|---|---|---:|---|
| (+8,+6) mm | v0 | 5/120, 4.2% (1.8–9.4%) | 236 | 244 / 236 / 0 |
| (+8,+6) mm | v1 | 120/120, 100% (96.9–100%) | 0 | 218 / 0 / 262 |
| (0,0) mm | v0 | 120/120, 100% (96.9–100%) | 0 | 479 / 0 / 1 |
| (0,0) mm | v1 | 9/120, 7.5% (4.0–13.6%) | 231 | 171 / 231 / 78 |

Relative to v0, v1 gained 115 paired cycles and lost zero with bias (+95.8 percentage points). It gained zero and lost 111 in the control (−92.5 points). Every incomplete cycle left at least one brick outside its zone. Every arm of the experiment used zero retries, operator interventions and mid-cycle resets. The harness automatically scattered a new scene before each cycle.

In biased v1 all 480 grips succeeded and all four bricks ended inside their zones on every cycle. The point-target judge still labelled 262 steps dropped. That judge uses a 10 mm target radius in observed coordinates. A brick centred at the physical target can appear 10 mm off-centre from bias alone, before noise. The zone judge accepts the whole footprint anywhere inside the correct rectangle. The saved grip trace and final poses let the two judgements be audited independently.

## Training and transfer

Fresh v0 used zero corrections. The 40 biased training layouts produced 160 sorting episodes, 80 per kind, with 91 placed and 69 not lifted by the existing step judge. The learner used true pre-pick position minus observed position for all 160 labels. This is privileged supervision available in the fake world. The held-out planner received observed blocks only. At the fitted reference positions the saved v1 corrections in mm were (−7.93, −5.98) for yellow and (−7.79, −6.04) for khaki. The learner also fitted its ordinary small position-dependent slopes. The experiment reloaded the serialized policy before scoring. No holdout fit or policy selection took place.

The injected fixed error, 2 mm per-axis observation noise, perfect colour identification, zero yaw and instantaneous arrivals define the test conditions. Layout variation comes from permuting the four source spots and jittering their centres. The local experiment reads the cell URDF plate geometry and CAD brick data. It exercises the fake cup capture and release rules. It supplies no measurements of joint motion, collision clearance, real images or hardware reliability.

## Implementation

- Added a sort episode task, a four-target colour assignment and a final inventory, rotated-footprint and height judge. Its cycle labels distinguish outside zone, wrong colour zone, inventory mismatch, raised brick and a retained grip. The tests accept a correct scene and reject reversed colours, a missing brick, overhang and stacking.
- Reused World scatter, visibility, seeded observation error, cup capture, carry and release. A local body sends planned moves straight to World.arrived. A single initial observation assigns one target per requested brick. Separated source and destination areas keep unattempted sources clear.
- Reused the standard attempt runner, seven-move plan, point-target judge, Episode move and holding telemetry, JSON-lines representation, fake-truth pick learner, policy serialization and Wilson intervals. Only the research runner joins final-scene verdicts into a cycle metric. Sorting data and v1 stay in the research folder.

## Reproduce

From the repository root with Python 3.12 and the project dependencies installed:

```sh
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/colour-sort/study.py runs/colour-sort
diff docs/research/colour-sort/summary.json runs/colour-sort/summary.json
diff docs/research/colour-sort/cycles.jsonl runs/colour-sort/cycles.jsonl
diff docs/research/colour-sort/policy.json runs/colour-sort/policy.json
```

The [protocol](protocol.md) was committed before holdout evaluation. The [summary](summary.json), [cycle records](cycles.jsonl), [trained policy](policy.json) and [2,080 attempt records](episodes.jsonl.gz) contain the measured evidence. Episode IDs and timestamps are generated at execution. A second execution reproduced identical cycle records, policy and summary. Run figure.py with the same interpreter and PYTHONPATH to regenerate the plot from the saved records.
