# robot_loop/cmd/

Command-line entry points. Each one parses its arguments, builds the adapters it needs, and calls the application or the domain.

Run one from the repo root with `uv run python -m robot_loop.cmd.NAME`. A command that reads R2, Basin or Alloy needs `uv run --env-file .env python -m robot_loop.cmd.NAME`. Every command takes `--help`.

| Command | What it does | Usage |
|---|---|---|
| `run_fake` | Runs rounds of evaluate, learn and retrain against the pretend arm and prints success per version | `run_fake --task stack --rounds 4` after starting `fake_robot.py` |
| `run_robot` | Runs a policy version on the arm and publishes every attempt; attended unless `--auto` | `run_robot --policy policies/v1.json --suite test --task stack --address 192.168.1.10 --cameras 0,1 [--auto]` |
| `look` | Prints the blocks the webcams see in robot WORLD millimetres, without talking to the controller | `look --cameras 0,1` |
| `camera_pose` | Fits a camera's pose to the A3 sheet's markers and writes its file | `camera_pose --camera cam_a [--device 0 \| --image shot.jpg]` |
| `camera_lens` | Fits a camera's lens to pictures of the tilted A3 sheet and writes its file | `camera_lens --camera cam_a [--images a.jpg b.jpg]` |
| `train` | Reads attempts and writes the next `policies/vN.json`, weighting real attempts above simulated ones | `train [--from basin\|r2\|local] [--since TIME] [--weight robot=1 --weight sim=0.2]` |
| `report` | Prints success per source and version, the stack rate and placed steps per level, and the top causes | `report [--from basin\|r2\|local] [--since TIME]` |
| `query` | Runs one read-only SQL query against the robot tables | `query [--json] "SELECT ... FROM robot.episodes"` |
| `relabel` | Publishes a new label for an attempt; the newest label is the true one | `relabel ID CAUSE --by operator\|triage-agent [--outcome OUTCOME] [--note TEXT]` |
| `sync_sim` | Downloads a batch run's bundles from Antioch, uploads them to R2 and keeps its episode rows in `runs/sim/` | `sync_sim RUN_ID` |
| `upload_bundles` | Uploads bundles saved in a local folder to R2, each manifest last | `upload_bundles runs/robot/telemetry` |
| `replay_raw` | Sends every raw bundle in R2 through the pipeline again | `replay_raw [--source robot] [--since 2026-12-05]` |
| `measurements` | Prints the newest saved version of each measurements section from R2 as JSON | `measurements` |

`wiring.py` is not a command. It loads `.env` and builds the reader and sinks the commands share.

## Rules

- Keep commands to wiring. A loop worth testing goes in `robot_loop/application/`, and a rule goes in `robot_loop/domain/`.
- Every command opens with a docstring of at most two lines plus one usage line, and reads secrets only from `.env`.
- `run_robot` is the only command that talks to the real arm. Only Alastair's Claude runs it against `192.168.1.10`, and Alastair starts `--auto` himself.
- A new or changed command updates its row here and the root's "Running the loops".
