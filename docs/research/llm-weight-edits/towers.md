# Seating and tower completion in MuJoCo

A follow-up edit built 30/32 towers on the look-camera layouts. The independent API edit built 0/32, the grip-trained PPO control built 0/32, and the zero-correction v0 built 32/32. Under servo bias, the follow-up edit built 0/16. Each layout ran every policy from a fresh physics cell.

| Completed towers (Wilson 95% interval) | Look, seeds 22000–22031 | Servo, seeds 23000–23015 |
|---|---|---|
| v0 | 32/32 (89.3–100%) | 0/16 (0–19.4%) |
| API pick edit | 0/32 (0–10.7%) | 1/16 (1.1–28.3%) |
| Grip-trained PPO | 0/32 (0–10.7%) | 2/16 (3.5–36.0%) |
| Joint edit | 30/32 (79.9–98.3%) | 0/16 (0–19.4%) |

The joint edit starts with the frozen API pick edit and scales every final pick and place output row and bias by 0.1. This is a chat-authored follow-up selected after observing pilot failures. The gradient control previously trained on grip reward only. This comparison establishes performance for the frozen candidates. A tower-reward training comparison with matched development budgets remains open.

In the 12-layout pilot, the API edit and unchanged v8 each built 0/12 towers (95% CI 0–24.2%). In a separate 24-layout diagnostic, holding the API pick head fixed and zeroing the place output improved base placement from 3/24 to 22/24, but both built 0/24 towers (0–13.8%). Halving the place output also built 0/24. Twenty upper attempts with zero place output ended above the seated height. On the fresh 32-layout set, the joint edit placed 92 of 94 upper attempts. Both remaining attempts stopped at level 2 with the judge's not_seated outcome. Step counts share towers and are descriptive.

The local full-arm loop uses the repository's CAD collision meshes, MuJoCo dynamics and stack judge, including retries. A seated placement requires the observed centre within 10 mm and top height within 5 mm. Look has one fixed Gaussian XY offset per layout (1.3 mm per axis); servo uses the project's measured bias generator. This omits per-frame perception noise. The two camera suites have different seeds. Antioch confirmation is pending the slot handoff.

## Replay

From the issue branch with Python 3.12, PyTorch and MuJoCo 4.0.1 installed, use fresh output directories:

```bash
mkdir -p /tmp/mj159-src
git archive a2e1cb9678c9dbf975ab4ff1f4a918c99ae020a3 | tar -x -C /tmp/mj159-src
d=docs/research/llm-weight-edits
PYTHONPATH=. python "$d/probe.py" --export-dir /tmp/mj159-policies >/dev/null
PYTHONPATH=. python "$d/towers.py" /tmp/mj159-src /tmp/mj159-policies 12
PYTHONPATH=. python "$d/towers.py" /tmp/mj159-src /tmp/mj159-policies 24 --ablation
PYTHONPATH=. python "$d/towers.py" /tmp/mj159-src /tmp/mj159-policies 32 --joint
PYTHONPATH=. python "$d/towers.py" /tmp/mj159-src /tmp/mj159-policies 16 --joint --servo
```

The four tower JSONL files alongside this note contain every seed, step outcome and stopping reason.
