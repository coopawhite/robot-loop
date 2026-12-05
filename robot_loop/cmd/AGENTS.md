# robot_loop/cmd/

Command-line entry points. Each one parses its arguments, builds the adapters it needs, and calls the application or the domain. Run one with `uv run python -m robot_loop.cmd.NAME`.

- `run_robot` runs a policy on the real or pretend arm, attended or unattended (`--auto`).
- `look` prints the bricks the webcams see without talking to the controller. Anyone may run it, on the arm laptop's webcams or on saved pictures.
  - `uv run python -m robot_loop.cmd.look` reads the devices named in `calibration/cameras/cam_a.json` and `cam_b.json`.
  - `--cameras 1,2` picks other webcam numbers, in the order cam_a, cam_b.
  - `--cameras tests/fixtures/arm/scatter/cam_a.jpg,tests/fixtures/arm/scatter/cam_b.jpg` runs it on a saved shot.
  - `--save DIR` also writes one full-size frame per camera into DIR.
  - `--calibration` picks the calibration file, by default `calibration/robot.json`.
  - A real shot becomes a test when its folder, holding `cam_a.jpg`, `cam_b.jpg` and a `positions.json` with a `bricks` list, goes into `tests/fixtures/arm/`.
- `run_fake` runs evaluate, learn and train rounds against the pretend arm.
- `train` writes the next policy from the stored attempts, and `report` prints success per source and version.
- `query` runs read-only SQL against the tables, and `relabel` publishes a new label.
- `sync_sim`, `upload_bundles` and `replay_raw` move bundles into R2 and through the pipeline.
- `wiring.py` loads `.env` and builds the reader and sinks the commands share.

## Rules

- Keep commands to wiring. A loop worth testing goes in `robot_loop/application/`, and a rule goes in `robot_loop/domain/`.
- Every command opens with a docstring of at most two lines plus one usage line, and reads secrets only from `.env`.
