# Data

Every attempt, real or simulated, is published as a telemetry bundle to R2 and lands in the Iceberg tables described in [pipeline.md](pipeline.md). Those tables are the one store that the trainer and the agents read. The repo holds code, policies and triage reports.

## Where it goes

| Data | Written by | Lives in |
|---|---|---|
| Real attempts | `robot_loop/cmd/run_robot.py` on Alastair's laptop | R2 `raw/robot/`, then the `robot.episodes`, `robot.frames` and `robot.reviews` tables |
| Simulated attempts | the `lrmate_batch` scenario on Antioch | R2 `raw/sim/`, then the same tables |
| Fake attempts | `robot_loop/cmd/run_fake.py --publish r2` | R2 `raw/fake/`, then the same tables |
| Pictures | every body that has cameras | R2 `raw/<source>/.../images/`, 640 px wide, named in each episode row |
| Full-resolution video | Alastair's kit | His laptop, copied to a USB stick at the end of the day |
| Policies | `robot_loop/cmd/train.py` | `policies/v<n>.json` in git |
| Triage reports | the robot triage agent | `runs/robot/triage/<batch>.md` in git |

## How a real batch is captured

`robot_loop/cmd/run_robot.py` runs in one of two modes.

- **Unattended (`--auto`).** Alastair resets the table with one block in view and starts the run once. Each attempt places the block on a random free target, and the next attempt picks it up from there, so the table resets itself. The run pauses for him to reset the table when no block is in view, when the robot needs attention, or after three attempts in a row cannot move. Creating a `STOP` file in the output folder ends the run after the current attempt. The judge labels every attempt, and anyone can add a label later with `robot_loop/cmd/relabel.py`.
- **Attended (default).** He types yes before each attempt moves the arm, then presses Enter to accept the judged outcome or types a different one and a note.

`--task` picks what each run does. `place` (the default) moves one block per attempt. `stack` builds the tower from blocks standing on the free spots, one step per block, and `unstack` takes a full tower down to the free spots. Attended, he approves each step and confirms its outcome, and the run stops when he answers anything but yes or a step would leave the limit box. Unattended, `--task stack` or `--task unstack` runs `--n` cycles of a stack run followed by an unstack run. It checks that the robot is ready before each step, and pauses for him to stand the blocks on the free spots whenever a run stops early. A `STOP` file ends the run after the current stack and unstack cycle. The stack spot and the free spots are `stack` and `targets` in the calibration file.

In both modes:

1. Alastair runs `robot_loop/cmd/run_robot.py --policy policies/vN.json --suite test` or `--suite learn --n 20`, adding `--auto` for an unattended run.
2. For each attempt the script saves before and after pictures and runs the judge.
3. The script publishes the attempt with `publish_telemetry` straight away. If the network is down, it writes the bundle to the local sink and uploads the folder when the network returns.
4. The bundle's manifest starts the pipeline, and the attempt appears in the tables within a couple of minutes.

A correction is a new label: `robot_loop/cmd/relabel.py` publishes a label bundle beside the attempt's files, and the newest label per attempt is true. An attempt can be labelled any number of times.

## Checks

- Every published bundle parses with `robot_loop.domain.log.from_line` and has a manifest that lists only files it uploaded.
- `robot_loop/cmd/report.py` prints success per source and policy version from the tables.
