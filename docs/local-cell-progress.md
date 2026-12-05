# Local cell progress

How `policies/v16.json` does once the bricks move, the light changes and the landing misses the way the arm does. A row is one finished comparison. v16 is the −1.05 mm Y place tuned on seed 7's fixed spots. The file is not rewritten; a better correction is the next version.

The camera column says whether the arm looked at a picture. `numeric` adds the measured camera error to the true pose, so a lighting change does not move what it sees. `rendered` is the real vision on the camera pictures.

| When (UTC) | Where | Policy | Places | Camera | Light in the picture | Landing | Towers |
|---|---|---|---|---|---|---|---|
| 06:32 | Antioch [a7e03b89](https://console.antioch.com/scenarios/a7e03b89a7ef49faa3076bdcc41ba29c?org_id=org_HnzN6KJUhcYpReO2) | v16 correction, file named v14 | fixed free spots | numeric, seed 7 (−0.17, 1.05) mm | no | Isaac seat | 30/30 |
| 06:43 | Antioch [a0222ba4](https://console.antioch.com/scenarios/a0222ba4b87b46c49ba471c450a97b33?org_id=org_HnzN6KJUhcYpReO2) | v16 | fixed free spots | numeric, seed 7 (−0.17, 1.05) mm | no | Isaac seat | 30/30 |
| 06:52 | Antioch [e172c657](https://console.antioch.com/scenarios/e172c657937b46cc935e6b3f360fc513?org_id=org_HnzN6KJUhcYpReO2) | v16 | jittered, ±20 mm | numeric, seed 7 (−0.17, 1.05) mm | no | Isaac seat | 28/30 |
| 06:54 | MuJoCo, seeds 1–11 | v0 | new place on the sheet each cycle, same sequence for every policy | numeric, drawn per seed | no | measured, mean (1.68, −1.6) mm, spread about 6.5 mm | 0/110 |
| 06:54 | MuJoCo, same layouts | v16 | same as the v0 row | same | no | same | 1/110 |
| 07:01 | Antioch [798e2a08](https://console.antioch.com/scenarios/798e2a085586484da78332b1862db995?org_id=org_HnzN6KJUhcYpReO2) | v16 | anywhere on the sheet | numeric, seed 7 (−0.17, 1.05) mm | no | Isaac seat | 28/30 |
| 07:18 | MuJoCo, one yellow brick | none | on the sheet, arm at the park pose | rendered | yes: light 1100 finds it within 5 mm, light 200 loses it | not a tower | — |

The jittered Antioch batch placed 30/30, 29/30, 29/29, 28/29 and missed twice with `not_seated`. On the local cell both policies place about 63 of 111 level-0 bricks and then rest on the studs. v16's −1.05 mm shift does not beat v0 there, so it stays as it is.

The anywhere batch placed 30/30, 29/30, 29/29, 28/29 and missed twice with `not_seated`, the same level counts as the jittered batch. Isaac still seats inside the studs, without the local cell's 6.5 mm landing scatter.

`look` now reads the camera pictures when a stack run calls `see`. The marker sheet is in the frame and the bricks are painted into the vision bands. Those bands hold both colours while the dome is between 900 and 1300, so a cycle draws its light there. A dome at 200 drops the brick out of the picture.

Next: a short rendered stack on the local cell, bricks in a new place each cycle, then the same load on Antioch once that session is free.
