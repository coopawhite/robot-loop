# Near miss, 5 Dec 13:17: wrist camera vs the trolley's top handrail

Brick shuffle step 7 in AUTO (cordoned cell). The arm picked the yellow 2x4 at flange (-200, 350) with wrist +75 (R 114.125), then made one straight move at hover height to (-190, 540) with wrist -80 (R -40.875). That turned J6 from about -6 to about -150 degrees in a single move. It was descending to the place when Alastair stopped it, because the wrist camera was about to hit the orange top handrail of the trolley on the far side of the sheet.

- `log.jsonl` / `log.mcap`: every register write and readback. Step 5 (hover) arrived; step 6 (descend) did not answer before the stop.
- `plan.json`, `run_sheet.md`, `result.json`: the plan as run.
- `robot_readout_1322.txt`: read-only readout after the stop. The arm had been jogged back to flange (-188.5, 354.7, Z -6.5 world), R -40.9. Suction RO[3] still ON, holding.

What the collision model missed: the handrail was not in it (a disabled guess on the wrong side of the cell), and the tool bar's direction is not measured. Follow-up is in the issue that links this folder.
