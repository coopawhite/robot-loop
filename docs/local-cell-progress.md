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
| — | MuJoCo, 20 seeds × 10 cycles, no pick offset | v0 | free spots | numeric, real camera | no | none | 151/200 |
| — | same layouts | v16 | free spots | same | no | none | 144/200 |
| — | same layouts | v12 | free spots | same | no | none | 33/200 |
| — | same layouts | v15 | free spots | same | no | none | 1/200 |
| 07:30 | MuJoCo, 5 cycles, khaki offset on | v0 | fixed free spots | numeric, no noise | no | none | 0/5, level 0 missed |
| 07:30 | same layouts | v12 | fixed free spots | same | no | none | 0/5, levels 5/5, 5/5, 0/5 |
| 07:30 | same layouts | v15 | fixed free spots | same | no | none | 0/5, level 0 placed, level 1 missed |
| 07:30 | same layouts | v16 | fixed free spots | same | no | none | 0/5, level 0 missed |
| 07:42 | same layouts, yellow aimed on the brick | v0 | fixed free spots | same | no | none | 0/5, level 0 missed |
| 07:42 | same layouts, yellow aimed on the brick | v12 | fixed free spots | same | no | none | 5/5 |
| 07:44 | Antioch [b02b8d91](https://console.antioch.com/scenarios/b02b8d91a8f74bcdbe0f91aac90dfff8?org_id=org_HnzN6KJUhcYpReO2), session revision, not this branch | v16 | jittered, ±20 mm | numeric, seeded, error (5.32, 7.41) mm | no | Isaac seat | 0/30, levels 28/47, 4/34, 0/6 |
| 07:49 | Antioch [200c3254](https://console.antioch.com/scenarios/200c32547b064747a68ef8ec28c80115?org_id=org_HnzN6KJUhcYpReO2), same session revision | v16 | jittered, ±20 mm | numeric, real camera, seed 7 (−0.17, 1.05) mm | no | Isaac seat | 28/30, levels 30/30, 29/30, 29/29, 28/29 |
| 07:51 | MuJoCo, 5 cycles, khaki offset on | v16 | fixed free spots | numeric, error (−0.17, 1.05) mm, no noise | no | none | 0/5, level 0 dropped |
| 07:51 | same layouts | v16 | fixed free spots | numeric, error (5.32, 7.41) mm, no noise | no | none | 0/5, level 0 not lifted |
| 07:52 | MuJoCo, same five layouts as the 07:42 v12 row | v10 | fixed free spots | numeric, no noise | no | none | 0/5, levels 5/5, 5/5, then dropped |
| 07:52 | same layouts | v13 | fixed free spots | same | no | none | 0/5, level 0 dropped |
| 07:53 | same layouts | v15 | fixed free spots | same | no | none | 0/5, level 0 placed, level 1 not seated |
| 07:54 | same layouts, cup presses 12 mm | v0 | fixed free spots | same | no | none | 0/5, level 0 dropped |
| 07:54 | same layouts, cup presses 12 mm | v12 | fixed free spots | same | no | none | 5/5 |
| 07:56 | same layouts, brick heading kept, then reverted | v0 | fixed free spots | same | no | none | 5/5, so the carry was reverted |
| 07:56 | same layouts, brick heading kept, then reverted | v12 | fixed free spots | same | no | none | 5/5 |

The jittered Antioch batch placed 30/30, 29/30, 29/29, 28/29 and missed twice with `not_seated`. On the local cell both policies place about 63 of 111 level-0 bricks and then rest on the studs when the 6.5 mm landing spread is on. v16's −1.05 mm shift does not beat v0 there, so it stays as it is.

The anywhere batch placed 30/30, 29/30, 29/29, 28/29 and missed twice with `not_seated`, the same level counts as the jittered batch. Isaac still seats inside the studs, without that spread. The stack run no longer adds the spread.

`look` reads the camera pictures when a stack run calls `see`. The marker sheet is in the frame and the bricks are painted into the vision bands. Those bands hold both colours while the dome is between 900 and 1300.

A 200-cycle sweep with no pick offset ranks the policies the other way from the real arm: v0 76%, v16 72%, v13 19%, v12 16%, v15 0%. v16's interval sits on top of v0's. The real arm's best version is v12. v16 did run on the arm on 5 December and placed 3 of 17 stack steps, 10 of them a controller timeout rather than a miss.

With the khaki offset on, and the landing spread off, v12 places both khaki levels and v0 and v16 place none. v15 places the first khaki and misses the second. Nobody builds a tower. On these five layouts v12's first yellow is `not_seated` every time.

On the first layout the yellow is aimed at (−322.7, 340.8) and the khaki under it stands at (−326.5, 332.9), 8.8 mm away. The yellow lands at (−322.9, 340.7), 6.8 mm above a seated top, which is one stud. The aim is that khaki's look, and the look carries the pick offset. Leaving the offset off a brick that already stands on the stack spot makes v0 place its first brick, 5 of 5, so the stack run still shifts every khaki.

Alloy's report on the 22 real v16 episodes ([rpt_Y6dGK8uJAfLY](https://aus.usealloy.ai/reports/rpt_Y6dGK8uJAfLY)) says the recorded score is not the policy. Of the 18 episodes that are not placed, 14 are plain 30.4–30.5 s timeouts labelled `out_of_reach` with no arm state recorded: 9 show no arm motion and 5 show the arm moving. Three level-1 "drops" had every move arrive and the final pictures show the khaki tower standing; vision missed both khaki bricks. One level-0 drop was a vision miss too. On the steps the controller finished, the policy had built the level-1 tower.

Aiming every brick back on the shifted khaki made the second khaki land 6.3 mm off, so the yellow was never reached. Aiming only a brick that has no pick offset of its own, on these same five layouts: v0's first brick stays dropped, 5 of 5, and v12 places every level, 5 towers of 5.

The jittered batch on the Antioch session used a camera error of (5.32, 7.41) mm and built no towers: 28 of 47 level-0 steps placed, 4 of 34 level 1, and 0 of 6 level 2. That run is the session's revision, not the yellow-aim commit. The same revision with the real camera at seed 7, error (−0.17, 1.05) mm, built 28 of 30, the same level counts as the earlier jittered batch. The two misses are `not_seated`. On this branch, with the khaki offset on, that small error still drops v16's first brick, 5 of 5, and the 5 mm error means the cup never lifts it. The session's 28/30 is code without this offset. `feat/move-handshake` at `c19a63c` labels a plain timeout as `timeout`. The move records the phase the registers, the task list and the alarm page already show: not accepted, running, completed or faulted. It does not add a register the TOUCH program has not been shown writing. The branch is unmerged.

On the five layouts where v12 builds 5 of 5 and v0 builds none, v10 places both khaki levels and then drops the yellow, and v13 drops the first brick. v15 places the first khaki and the second lands on the shifted aim, 8.8 mm from the brick under it, one stud high. v12 is above v10, v13 and v15.

The local cup now presses the 12 mm in `calibration/robot.json`. On the same five layouts v12 still builds 5 of 5 and v0 still drops the first brick, so the press stays.

Keeping the brick's heading through the wrist turn made v0 build 5 of 5 as well as v12, so the carry still turns the brick with the wrist.

On the first of those layouts v10 aims the yellow at (−329.6, 327.5), where both khakis stand, and the yellow lands at (−342.7, 326.2), 13.1 mm to the side and one stud high, so the judge calls it dropped. The yellow's pick at that brick is (−1.35, −7.96), from a stored (−1.48, −6.33). The cup holds it (1.32, 8.01) mm off centre, and the wrist turning from −90° to 0° swings that hold to (−8.01, 1.32). The level-2 place (−5.13, −3.9) plus that swing is the 13 mm.

`policies/v18.json` keeps v16's picks and its −1.05 mm places, except yellow level 2. On the 15 v16 steps labelled placed there, the cameras saw the brick 4.8 mm off in Y, so that place is (0.93, 3.78). The earlier (1.4, 5.12) mixed in other versions and dropped labels. Alloy's check of the newer v16 batch measured 3.5 mm RMS on 14 placed steps and says a vanished khaki is not a place correction. `feat/seat-yellow` at `88ab20f` does the same aim in `next_step`, and with rendered cameras v12 builds 4 of 5. This branch already aims the yellow that way and builds 5 of 5 on numeric looks, so `88ab20f` stays unmerged.

`feat/khaki-relook` at `fd94f35` looks once more before a real stack step is called dropped, and keeps the second look only when that look says the brick is placed. The judge itself does not look again. The branch is unmerged. `feat/move-handshake` still has no commit of its own.

Next: a move handshake that records accepted, ran, completed or faulted, and a second look before a khaki tower is called dropped. A −1.05 mm place on v16 cannot help a run that never picks the first brick.
