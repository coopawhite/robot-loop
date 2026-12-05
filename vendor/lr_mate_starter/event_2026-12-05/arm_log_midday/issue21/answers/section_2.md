**DRAFT for Alastair to OK before anything is posted to issue #21.**

## 2. The TOUCH2 height limit

```json
{
 "touch2_line9_mm": 500
}
```

Line 9 of TOUCH2 is `IF R[13]>500,JMP LBL[90]`, read back from the controller at 12:06 on 5 Dec (40 of 40 lines matching), so the controller's ceiling is 500 mm above the sheet, not the 300 mm in `calibration/robot.json`. The box changed at the same time: lines 4-7 now allow X -510 to 160 and Y 150 to 745 (the issue and `calibration/robot.json` still say X -505 to 105, Y 185 to 695).

`hover_300_clear` is left out on purpose: the 300 mm hover has NOT been tested yet. It will be added once Alastair has jogged the cup there.

Notes for the sim: the robot's tool 1 reports the flange, so with the cup tip on the sheet the pendant reads Z -74.717 (PR[21]), while the repo's frame puts the sheet at WORLD z -325 (cup tip); the difference is the 250.283 mm tool. R[13] is the height above PR[21] either way, the same as the repo's `height`. The 500 mm ceiling is a box, not a promise: the robot_lab kit's reach scan (cup down) gets about 500-625 mm over the sheet but only about 320 mm at the far -X corner, so the arm itself refuses some high targets the box allows.
