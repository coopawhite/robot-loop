# calibration/

Measured facts about the cell, as JSON files that the arm, the pretend arm and the simulator read. Positions are robot WORLD millimetres.

| File | What it is | Who edits it |
|---|---|---|
| `robot.json` | The real arm's calibration: where the A3 sheet sits in robot WORLD, the plate bricks stand on (`plate_z`), the work area, the limit box the laptop enforces, the stack spot, the free spots, the park pose, the cup's offset from the flange and the square block kind | The arm stream, which is Alastair, from measurements at the arm |
| `robot.example.json` | The shape of `robot.json` with sample values, with no park pose | The stream that changes the shape of `robot.json`, in the same pull request |
| `fake.json` | The same shape for the pretend arm, with a park pose, used by `run_fake` and the tests | The stream that changes the shape of `robot.json` |
| `cameras/<name>.json` | One webcam: its device number, image size, lens and pose; the sim's cameras read the same files | The cell stream; `camera_pose` and `camera_lens` write them, and they run again whenever a camera moves |

## Rules

- Change a file only with a measurement or a command that writes it, and say in the pull request what was measured.
- A change to the shape of `robot.json` updates `robot.example.json`, `fake.json`, `robot_loop/adapters/robot/calibration.py` and the tests together.
- A shift of the sheet in WORLD moves `sheet_to_world` in `robot.json` and both camera files' `position_mm` and `look_at_mm` by the same amount, so the cameras keep their place over the sheet.
- Vision places pixels on the plate from the camera files alone, so the sheet stays off the table during runs. After any camera moves, lay the sheet back where `sheet_to_world` puts it, with its top at `sheet_to_world.z`, and run `camera_pose` for that camera. `look` warns when markers in view sit more than 5 mm from where a camera file puts them.
- `work_area` in `robot.json` is the convex polygon, corner by corner in WORLD mm, where bricks may stand: vision reports bricks in it, the cell check refuses bricks outside it, and reset places keep 32 mm inside it. Without it the area is the sheet. The arm laptop's is the bare plate both cameras see, x -420 to 60 and y 185 to 585: 35 mm in from the plate's side edges as the cameras place them (about x -455 and 95), the limit box's y 185 toward the robot base, and the sheet's far edge, y 585, toward the handrail.
- `plate_z` in `robot.json` is the WORLD z of the plate the bricks stand on, -330 for the bare plate under the 5 mm sheet board; without it the bricks stand on the sheet. The real arm's body sends heights less `sheet_to_world.z - plate_z`, because PR[21] is the cup tip on the sheet. Check it by touching the bare plate with the cup: the flange should read about Z -79.7.
- The arm-placed brick shots in `tests/fixtures/arm/` check the sheet against the arm's WORLD to 5 mm. Anyone may run the check: `uv run pytest -q tests/test_vision.py -k measured`.
- `cup_offset_mm` in `robot.json` is where the cup tip sits from the flange axis, in WORLD mm when R[15] is 0. It turns with R[15], and `robot_loop.domain.tool.flange_for` uses it to aim the flange so the cup lands on a target. It is the cup offset c fitted to the arm-placed shots as `look` reads them through the camera files. The pretend arm and the sim have their cup on the flange, so `fake.json` has no offset. Anyone may check it: `uv run pytest -q tests/test_vision.py -k flange_for`.
- `grip_press_mm` in `robot.json` is how far the cup presses into a brick's top to seal on it, 12 mm until the seal test at the arm gives a number. `RobotBody` plans its grips with it. The pretend arm and the sim use 5 mm, so their policies stay comparable, and `fake.json` has no value.
- `RobotBody.move` sends the flange that puts the cup tip on the target, using `cup_offset_mm`. The pretend arm and the sim send the target itself.
- `antioch.yaml` syncs `robot.json` and `cameras/` into the simulator, so a change here changes the next sim run.
