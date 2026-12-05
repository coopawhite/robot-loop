# sim/

Antioch scenarios for the LR Mate cell. Antioch calls them, so they are entry points like `robot_loop/cmd/`: each one builds the simulated arm from `robot_loop/adapters/isaac/`, drives it through `robot_loop/application/`, and records checks with `run.check`.

## Rules

- Keep scenarios to wiring and checks. The simulated arm lives in `robot_loop/adapters/isaac/`, and the attempt loop in `robot_loop/application/`.
- Import Isaac Sim and Antioch modules inside the scenario function, so tests and discovery work on a laptop.
- Ask Cooper before running anything on Antioch. The account has one session at a time, runs under his login and is watched by the organisers. Release the session as soon as a check finishes.
- `docs/specs/sim.md` lists each scenario and the checks it must pass.

## From a stack batch to the next policy

The sim stream runs these from the repo root, signed in to Antioch with Cooper's login. The login has one session at a time, so release each session as soon as its run ends.

1. Run an exploration batch. Each of its `attempts` is a stack run followed by an unstack run around the stack spot and free spots in `calibration/robot.json`, and it uses the newest policy in `policies/`. The seed sets the hidden camera error.

   ```bash
   uv run antioch scenario run lrmate_batch --set task=stack --set attempts=60 --set explore_mm=10 --set seed=7 --timeout 75m --no-stream
   uv run antioch session list
   uv run antioch session release SESSION_ID
   ```

   A new session takes several minutes to render its first camera frame, and `render` waits up to ten.

2. Publish the batch and keep its rows. This uploads every bundle to R2 and writes `runs/sim/RUN_ID.jsonl`.

   ```bash
   uv run --env-file .env python -m robot_loop.cmd.sync_sim RUN_ID
   ```

3. Train the next version from the batch's bundles. This writes `policies/vN.json`.

   ```bash
   uv run python -m robot_loop.cmd.train --from local --root outputs/sim-sync/RUN_ID/unpacked/telemetry
   ```

4. Evaluate the new version with the same seed and no exploration, so that it faces the same camera error.

   ```bash
   uv run antioch scenario run lrmate_batch --set task=stack --set attempts=30 --set explore_mm=0 --set seed=7 --timeout 60m --no-stream
   ```

5. Open a pull request with `policies/vN.json` and `runs/sim/RUN_ID.jsonl`. Put the run ids, and the stack rate and steps placed at each level for both versions, in its description.
