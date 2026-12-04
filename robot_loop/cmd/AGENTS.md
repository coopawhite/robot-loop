# robot_loop/cmd/

Command-line entry points. Each one parses its arguments, builds the adapters it needs, and calls the application or the domain. Run one with `uv run python -m robot_loop.cmd.NAME`.

- `run_robot` runs a policy on the real or pretend arm, attended or unattended (`--auto`).
- `look` prints the blocks the webcams see without talking to the controller.
- `run_fake` runs evaluate, learn and train rounds against the pretend arm.
- `train` writes the next policy from the stored attempts, and `report` prints success per source and version.
- `query` runs read-only SQL against the tables, and `relabel` publishes a new label.
- `sync_sim`, `upload_bundles` and `replay_raw` move bundles into R2 and through the pipeline.
- `wiring.py` loads `.env` and builds the reader and sinks the commands share.

## Rules

- Keep commands to wiring. A loop worth testing goes in `robot_loop/application/`, and a rule goes in `robot_loop/domain/`.
- Every command opens with a docstring of at most two lines plus one usage line, and reads secrets only from `.env`.
