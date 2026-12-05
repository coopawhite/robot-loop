# calibration/

Measured facts about the cell, as JSON files that the arm, the pretend arm and the simulator read. Positions are robot WORLD millimetres.

| File | What it is | Who edits it |
|---|---|---|
| `robot.json` | The real arm's calibration: where the A3 sheet sits in robot WORLD, the limit box the laptop enforces, the stack spot, the free spots, the park pose, the cup's offset from the flange and the square block kind | The arm stream, which is Alastair, from measurements at the arm |
| `robot.example.json` | The shape of `robot.json` with sample values, with no park pose | The stream that changes the shape of `robot.json`, in the same pull request |
| `fake.json` | The same shape for the pretend arm, with a park pose, used by `run_fake` and the tests | The stream that changes the shape of `robot.json` |
| `vision_noise.json` | Each brick kind's bias, scatter and miss rate as the real vision reports bricks in the sim's rendered frames, which `run_fake --vision-noise` reads | Whoever reruns `lrmate_look_check`, from its `vision_noise.json` artifact |
| `cameras/<name>.json` | One webcam: its device number, image size, lens and pose; the sim's cameras read the same files | The cell stream; `camera_pose` and `camera_lens` write them, and they run again whenever a camera moves |

## Rules

- Change a file only with a measurement or a command that writes it, and say in the pull request what was measured.
- A change to the shape of `robot.json` updates `robot.example.json`, `fake.json`, `robot_loop/adapters/robot/calibration.py` and the tests together.
- A shift of the sheet in WORLD moves `sheet_to_world` in `robot.json` and both camera files' `position_mm` and `look_at_mm` by the same amount, so the cameras keep their place over the sheet.
- The arm-placed brick shots in `tests/fixtures/arm/` check the sheet against the arm's WORLD to 5 mm. Anyone may run the check: `uv run pytest -q tests/test_vision.py -k measured`.
- `cup_offset_mm` in `robot.json` is where the cup tip sits from the flange axis, in WORLD mm when R[15] is 0. It turns with R[15], and `robot_loop.domain.tool.flange_for` uses it to aim the flange so the cup lands on a target. It is the fitted cup offset c from the arm-placed shots, turned by PR[21]'s R of 39.125°. The pretend arm and the sim have their cup on the flange, so `fake.json` has no offset. Anyone may check it: `uv run pytest -q tests/test_vision.py -k flange_for`.
- `grip_press_mm` in `robot.json` is how far the cup presses into a brick's top to seal on it, 12 mm until the seal test at the arm gives a number. `RobotBody` plans its grips with it. The pretend arm and the sim use 5 mm, so their policies stay comparable, and `fake.json` has no value.
- `RobotBody.move` sends the flange that puts the cup tip on the target, using `cup_offset_mm`. The pretend arm and the sim send the target itself.
- `antioch.yaml` syncs `robot.json` and `cameras/` into the simulator, so a change here changes the next sim run.
