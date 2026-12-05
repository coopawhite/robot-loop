# Local cell progress

How `policies/v16.json` does once the bricks move, the light changes and the landing misses the way the arm does. A row is one finished comparison. v16 is the −1.05 mm Y place tuned on seed 7's fixed spots. The file is not rewritten; a better correction is the next version.

The camera column says whether the arm looked at a picture. `numeric` adds the measured camera error to the true pose, so a lighting change does not move what it sees. `rendered` is the real vision on the camera pictures.

| When (UTC) | Where | Policy | Places | Camera | Light in the picture | Landing | Towers |
|---|---|---|---|---|---|---|---|
| 06:32 | Antioch [a7e03b89](https://console.antioch.com/scenarios/a7e03b89a7ef49faa3076bdcc41ba29c?org_id=org_HnzN6KJUhcYpReO2) | v16 correction, file named v14 | fixed free spots | numeric, seed 7 (−0.17, 1.05) mm | no | Isaac seat | 30/30 |
| 06:43 | Antioch [a0222ba4](https://console.antioch.com/scenarios/a0222ba4b87b46c49ba471c450a97b33?org_id=org_HnzN6KJUhcYpReO2) | v16 | fixed free spots | numeric, seed 7 (−0.17, 1.05) mm | no | Isaac seat | 30/30 |
| 06:52 | Antioch [e172c657](https://console.antioch.com/scenarios/e172c657937b46cc935e6b3f360fc513?org_id=org_HnzN6KJUhcYpReO2) | v16 | jittered, ±20 mm | numeric, seed 7 | no | Isaac seat | running |
| 06:54 | MuJoCo, seeds 1–3 of 1–11 | v0 | new place on the sheet each cycle, same sequence for every policy | numeric, drawn per seed | no | measured, mean (1.68, −1.6) mm, spread about 6.5 mm | 0/10, 0/10, 0/10 |
| 06:54 | MuJoCo, same layouts | v16 | same as the v0 row | same | no | same | not started |

Level counts for the three finished v0 seeds: seed 1 L0 5/10 L1 1/5, seed 2 L0 4/10 L1 1/4, seed 3 L0 9/10 L1 2/9 L2 1/2 L3 0/1. The towers stop on the studs.

Next: let the paired MuJoCo run finish, read the jittered Antioch batch, then make `look` read the rendered cameras so the light is in the picture.
