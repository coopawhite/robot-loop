# robot_loop/cmd/

Command-line entry points. Each one parses its arguments, builds the adapters it needs, and calls the application or the domain. Run one with `uv run python -m robot_loop.cmd.NAME`.

- `run_robot` runs a policy on the real or pretend arm, attended or unattended (`--auto`), for single-brick places or stack and unstack runs (`--task`).
- `look` prints the blocks the webcams see without talking to the controller.
- `run_fake` runs evaluate, learn and train rounds against the pretend arm.
- `train` writes the next policy from the stored attempts, and `report` prints success per source and version.
- `query` runs read-only SQL against the tables, and `relabel` publishes a new label.
- `sync_sim`, `upload_bundles` and `replay_raw` move bundles into R2 and through the pipeline.
- `wiring.py` loads `.env` and builds the reader and sinks the commands share.

## Running on the real arm

Alastair starts every command that moves the real arm, at the arm, with the e-stop in reach. His Claude follows the `arm-manual-test` and `arm-loop-test` skills in `.agents/skills/`, which hold the exact commands and checks. Each command is one line and runs from the repo root in PowerShell or a Unix shell.

- An attended stack run builds the tower from bricks standing on the free spots, and Alastair types `yes` before each step: `uv run --env-file .env python -m robot_loop.cmd.run_robot --policy policies/vN.json --suite test --task stack --address 192.168.1.10 --calibration calibration/robot.json --cameras 1,2`. `--task unstack` takes a full tower down onto the free spots.
- An unattended run adds `--auto` and runs `--n` cycles of a stack run and an unstack run. It checks that the controller is ready before each step, and pauses for Alastair to stand the bricks on the free spots when a run stops early.
- The stack spot, the free spots and the park pose come from `stack`, `targets` and `park` in the calibration file. With a park pose, each step ends with the empty cup there, clear of both cameras, before they look.
- Creating `runs/robot/STOP` ends an unattended run after the current stack and unstack cycle: `uv run python -c "open('runs/robot/STOP', 'w').close()"`. Anyone may create it, because it never moves the arm.
- `report` and `train` read the stack steps from the R2 bundles with `--from r2`. The tables carry the stack columns only once #17's stream rebuild has run.
- Against the pretend arm, run `python vendor/lr_mate_starter/python/fake_robot.py --port 18080` and pass `--address 127.0.0.1:18080`. Pass picture files to `--cameras` in place of webcam numbers. Anyone may do this. Its attempts go to R2 as source `fake` whenever `.env` holds the R2 keys.

## Rules

- Keep commands to wiring. A loop worth testing goes in `robot_loop/application/`, and a rule goes in `robot_loop/domain/`.
- Every command opens with a docstring of at most two lines plus one usage line, and reads secrets only from `.env`.
