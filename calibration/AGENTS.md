# calibration/

Measured facts about the cell, as JSON files that the arm, the pretend arm and the simulator read. Positions are robot WORLD millimetres.

| File | What it is | Who edits it |
|---|---|---|
| `robot.json` | The real arm's calibration: where the A3 sheet sits in robot WORLD, the limit box the laptop enforces, the stack spot, the free spots, the park pose and the square block kind | The arm stream, which is Alastair, from measurements at the arm |
| `robot.example.json` | The shape of `robot.json` with sample values, with no park pose | The stream that changes the shape of `robot.json`, in the same pull request |
| `fake.json` | The same shape for the pretend arm, with a park pose, used by `run_fake` and the tests | The stream that changes the shape of `robot.json` |
| `cameras/<name>.json` | One webcam: its device number, image size, lens and pose; the sim's cameras read the same files | The cell stream; `camera_pose` and `camera_lens` write them, and they run again whenever a camera moves |

## Rules

- Change a file only with a measurement or a command that writes it, and say in the pull request what was measured.
- A change to the shape of `robot.json` updates `robot.example.json`, `fake.json`, `robot_loop/adapters/robot/calibration.py` and the tests together.
- `antioch.yaml` syncs `robot.json` and `cameras/` into the simulator, so a change here changes the next sim run.
