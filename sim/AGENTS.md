# sim/

Antioch scenarios for the LR Mate cell, in `lrmate.py`. Antioch calls them, so they are entry points like `robot_loop/cmd/`: each one builds the simulated arm from `robot_loop/adapters/isaac/`, drives it through `robot_loop/application/`, and records checks with `run.check`.

Run one from the repo root with `uv run antioch scenario run NAME --no-stream`, in your own session. `docs/specs/sim.md` lists each scenario's checks.

| Scenario | What it does |
|---|---|
| `lrmate_model_check` | Imports the cell URDF, moves through joint poses and saves a picture |
| `lrmate_cell_check` | Builds the measured cell, checks the cup tip against PR[21] and that a tower seats on its studs |
| `lrmate_touch_moves` | Checks straight-line moves, the limit box and out-of-reach moves |
| `lrmate_pick_place` | Checks that suction picks a brick and places it, and that a cup landing outside the cup room does not lift |
| `lrmate_batch` | Runs a batch of attempts: `--set task=place` for single bricks, `--set task=stack` for stack runs each followed by an unstack run; other options are `attempts`, `seed`, `explore_mm` and `speed` |

`expected_poses.json` holds the joint poses and where the URDF puts the flange and cup. `scripts/make_expected_poses.py` writes it.

## Rules

- Keep scenarios to wiring and checks. The simulated arm lives in `robot_loop/adapters/isaac/`, and the attempt loop in `robot_loop/application/`.
- Import Isaac Sim and Antioch modules inside the scenario function, so tests and discovery work on a laptop.
- Use your own Antioch login and session in the project in `antioch.yaml`, prefer `--no-stream`, and release the session with `uv run antioch session release ID` when your runs end.
- A new session spends about five minutes compiling shaders before its first camera frame; later runs on it render at once. So start one session per sitting and queue every run on it with `--session ID`, as below. Each run carries its own copy of the synced folders, so code and policy edits reach a warm session; only a `Dockerfile` or `antioch.yaml` change needs a new one.
- A batch keeps R2 credentials off Antioch: it saves bundles in the run's `bundles.tar.gz`, and `uv run --env-file .env python -m robot_loop.cmd.sync_sim RUN_ID` uploads them.
- A new or changed scenario updates this table, `docs/specs/sim.md` and the root's "Running the loops".

## From a stack batch to the next policy

The sim stream runs these from the repo root, signed in to Antioch with your own login, on one warm session for the whole sitting.

0. Start the session. It prints its id; the 45 minute idle window covers training between runs.

   ```bash
   uv run antioch session new --idle-timeout 45m
   ```

1. Run an exploration batch. Each of its `attempts` is a stack run followed by an unstack run around the stack spot and free spots in `calibration/robot.json`, and it uses the newest policy in `policies/`. The seed sets the hidden camera error.

   ```bash
   uv run antioch scenario run lrmate_batch --set task=stack --set attempts=60 --set explore_mm=10 --set seed=7 --timeout 75m --no-stream --session SESSION_ID
   ```

   The first run on the session waits about five minutes for its first camera frame, and `render` waits up to ten.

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
   uv run antioch scenario run lrmate_batch --set task=stack --set attempts=30 --set explore_mm=0 --set seed=7 --timeout 60m --no-stream --session SESSION_ID
   ```

5. Release the session once its last run ends.

   ```bash
   uv run antioch session release SESSION_ID
   ```

6. Open a pull request with `policies/vN.json` and `runs/sim/RUN_ID.jsonl`. Put the run ids, and the stack rate and steps placed at each level for both versions, in its description.
