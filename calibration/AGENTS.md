# calibration/

Measured facts about the cell, as JSON files that the arm, the pretend arm and the simulator read. Positions are robot WORLD millimetres.

| File | What it is | Who edits it |
|---|---|---|
| `robot.json` | The real arm's calibration: where the A3 sheet sits in robot WORLD, the limit box the laptop enforces, the stack spot, the free spots, the park pose, the cup's offset from the flange and the square block kind | The arm stream, which is Alastair, from measurements at the arm |
| `robot.example.json` | The shape of `robot.json` with sample values, with no park pose | The stream that changes the shape of `robot.json`, in the same pull request |
| `fake.json` | The same shape for the pretend arm, with a park pose, used by `run_fake` and the tests | The stream that changes the shape of `robot.json` |
| `cell.json` | The collision guard's cell: the suction tool's pieces, the direction of the tool bar's camera end, the clearances, the trolley handrail, and the size of the camera poles and cameras, which stand at the camera files' centres | The arm stream, from measurements at the arm |
| `cameras/<name>.json` | One webcam: its device number, image size, lens and pose; the sim's cameras read the same files | The cell stream; `camera_pose` and `camera_lens` write them, and they run again whenever a camera moves |

## Rules

- Change a file only with a measurement or a command that writes it, and say in the pull request what was measured.
- A change to the shape of `robot.json` updates `robot.example.json`, `fake.json`, `robot_loop/adapters/robot/calibration.py` and the tests together.
- A shift of the sheet in WORLD moves `sheet_to_world` in `robot.json` and both camera files' `position_mm` and `look_at_mm` by the same amount, so the cameras keep their place over the sheet.
- The arm-placed brick shots in `tests/fixtures/arm/` check the sheet against the arm's WORLD to 5 mm. Anyone may run the check: `uv run pytest -q tests/test_vision.py -k measured`.
- `cup_offset_mm` in `robot.json` is where the cup tip sits from the flange axis, in WORLD mm when R[15] is 0. It turns with R[15], and `robot_loop.domain.tool.flange_for` uses it to aim the flange so the cup lands on a target. It is the fitted cup offset c from the arm-placed shots, turned by PR[21]'s R of 39.125°. The pretend arm and the sim have their cup on the flange, so `fake.json` has no offset. Anyone may check it: `uv run pytest -q tests/test_vision.py -k flange_for`.
- `antioch.yaml` syncs `robot.json` and `cameras/` into the simulator, so a change here changes the next sim run.

## Updating `cell.json`

`cell.json` is the only place the collision guard's geometry lives, so a new measurement is a data change to this one file. `robot_loop/adapters/robot/cell.py` reads it and `docs/specs/collision.md` describes it.

- Obstacles are capsules in robot WORLD x and y and mm above the sheet: a segment `from` to `to` grown by `r`. A round bar such as the handrail is its axis and half its diameter.
- The camera poles and cameras are not in `cell.json`: `camera_poles` names the camera files and gives only the radii, and each pole stands under `position_mm` in `cameras/<name>.json`. So a shift of the camera files, as in #84, moves them too.
- The handrail was measured with the arm kit's own camera model (`realcam/poses.json` and `sheet2robot.json`), not with these camera files, and keeps that basis: it did not move with #84's shift. Say which basis a new measurement uses in its `note`, and convert it into robot WORLD before it goes in. A z in the kit's cup-tip world, where the sheet top is -325, is z + 325 mm above the sheet; a z in the controller's flange frame (tool 1), where the sheet top reads -74.717, is z + 74.717.
- Tool pieces are capsules in mm along the tool bar towards its camera end, across it, and down from the flange face, with the cup's lip at `tool_length_mm`. The cup is named `suction cup` and may touch the plate; every other piece may not.
- `bar_yaw_deg` is the direction of the bar's camera end at wrist angle 0 (R 39.125), in degrees counter-clockwise from WORLD +x. `null` checks both ends of the bar.
- Mark a guess with `"measured": false` on an obstacle; the arm laptop prints a warning naming it whenever `RobotBody` starts. Put where a number came from, and its uncertainty, in the item's `note`.
- After a change, run `uv run pytest -q tests/test_robot.py -k 1317` to see the 13:17 checks against the new numbers, then the whole suite.
