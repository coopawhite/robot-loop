# sim/

Antioch scenarios for the LR Mate cell, in `lrmate.py` and, for reinforcement learning, `rl.py`. Antioch calls them, so they are entry points like `robot_loop/cmd/`: each one builds the simulated arm from `robot_loop/adapters/isaac/`, drives it through `robot_loop/application/`, and records checks with `run.check`.

Run one from the repo root with `uv run antioch scenario run NAME --no-stream`, in your own session. `docs/specs/sim.md` lists each scenario's checks.

| Scenario | What it does |
|---|---|
| `lrmate_model_check` | Imports the cell URDF, moves through joint poses and saves a picture |
| `lrmate_cell_check` | Builds the measured cell, checks the cup tip against PR[21] and that a tower seats on its studs |
| `lrmate_look_check` | Draws the marker sheet, renders random tables and towers, and scores the real vision on the frames against the true poses; `scenes` and `seed` |
| `lrmate_touch_moves` | Checks straight-line moves, the limit box and out-of-reach moves |
| `lrmate_pick_place` | Checks that suction picks a brick and places it, and that a cup landing outside the cup room does not lift |
| `lrmate_batch` | Runs a batch of attempts: `--set task=place` for single bricks, `--set task=stack` for stack runs each followed by an unstack run; other options are `attempts`, `seed`, `explore_mm`, `speed`, `policy` (a file, or a table policy's JSON through `--rows`), `camera` (`seeded`, the default, for a hidden error of 8 to 12 mm, or `real` for the real arm's measured camera error and look noise), and `device` (`cpu` or `cuda`), `fabric` (default on) and `threads` (PhysX CPU threads, default 0; `-1` keeps Isaac's) for physics, `see=true` to find the bricks with the real vision in the rendered frames, and `layout` (`jittered`, the default, for up to 20 mm and 30 degrees around each free spot and a new layout each cycle; `fixed` for the free spots themselves, to reproduce runs from before layouts; or `anywhere` clear on the sheet) for where a stack run's bricks start |
| `lrmate_improve` | Runs rounds of the closed loop: explore, train, evaluate both versions from the same prescribed scenes, keep the better; options are `rounds`, `explore`, `eval`, `seed`, `explore_mm` and `speed` |
| `rl_train` | Trains the network policy on fast one-step stack episodes and tests it against version 0; see below |
| `rl_stack_eval` | Runs the full arm through stack cycles with version 0 and with a network policy, each cycle from the same layout and camera error; see below |

`expected_poses.json` holds the joint poses and where the URDF puts the flange and cup. `scripts/make_expected_poses.py` writes it.

## Rules

- Keep scenarios to wiring and checks. The simulated arm lives in `robot_loop/adapters/isaac/`, and the attempt loop in `robot_loop/application/`.
- Import Isaac Sim and Antioch modules inside the scenario function, so tests and discovery work on a laptop.
- Use your own Antioch login and session in the project in `antioch.yaml`, prefer `--no-stream`, and release the session with `uv run antioch session release ID` when your runs end.
- A new session without Kit's cache (below) spends about five minutes compiling shaders before its first camera frame; later runs on it render at once. So start one session per sitting and queue every run on it with `--session ID`, as below. Each run carries its own copy of the synced folders, so code and policy edits reach a warm session; only a `Dockerfile` or `antioch.yaml` change needs a new one.
- A batch keeps R2 credentials off Antioch: it saves bundles in the run's `bundles.tar.gz`, and `uv run python -m robot_loop.cmd.sync_sim RUN_ID` uploads them.
- A new or changed scenario updates this table, `docs/specs/sim.md` and the root's "Running the loops".
- The JSON learner and the network policy share one series of versions in `policies/`. A new policy takes the next number that is free on main, and it runs on Antioch or the arm only once its pull request has merged, so each number names one policy.

## Kit's shader cache

A new session compiles shaders for about five minutes before its first camera frame, unless the image holds Kit's cache. The `Dockerfile` copies `kit-cache/` to `/opt/kit-cache`; git tracks only its `.keep` and ignores the tar, and scenarios with `kit_cache=KIT_CACHE` load the save made on their engine, GPU and driver; with none that matches, Kit compiles as usual. The `robot-loop` R2 bucket keeps the current save under `kit-cache/`. Fetch it before `session new`, or the session's image is built without it:

```bash
fnox exec -- uv run python -c "import pathlib; from robot_loop.adapters.r2 import R2; k='kit-cache/kit-cache-isaac-sim-6.0.1-nvidia-rtx-pro-6000-blackwell-server-edition-580.178.04.tar'; p=pathlib.Path(k); p.parent.mkdir(exist_ok=True); p.write_bytes(R2().get(k))"
```

To refresh it after an engine, GPU or driver change, save the cache on a warm session, copy it home and upload it under the same key:

```bash
uv run antioch service exec -- python3 -c "import antioch; antioch.save_kit_cache('outputs/kit-cache')"
uv run antioch service cp sim:/workspace/project/outputs/kit-cache/NAME.tar kit-cache/
```

## From a stack batch to the next policy

The sim stream runs these from the repo root, signed in to Antioch with your own login, on one warm session for the whole sitting.

0. Start the session. It prints its id; the 45 minute idle window covers training between runs.

   ```bash
   uv run antioch session new --idle-timeout 45m
   ```

1. Run an exploration batch. Each of its `attempts` is a stack run followed by an unstack run around the stack spot and free spots in `calibration/robot.json`, and it uses the newest policy in `policies/`. The seed sets the hidden camera error, and `--set policy=policies/vN.json` runs a version other than the newest.

   ```bash
   uv run antioch scenario run lrmate_batch --set task=stack --set attempts=60 --set explore_mm=10 --set seed=7 --timeout 75m --no-stream --session SESSION_ID
   ```

   The first run on the session waits about five minutes for its first camera frame, and `render` waits up to ten.

2. Publish the batch and keep its rows. This uploads every bundle to R2 and writes `runs/sim/RUN_ID.jsonl`.

   ```bash
   uv run python -m robot_loop.cmd.sync_sim RUN_ID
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

6. Open a pull request with `policies/vN.json` and `runs/sim/RUN_ID.jsonl`. Put the run ids, and the stack rate and steps placed at each level for both versions, in its description, and add each run's row to `docs/sim-runs.md`.

## The closed loop in one run

`lrmate_improve` does steps 1 to 4 above with no one between them, for `rounds` rounds on one hidden camera error set by `seed`. Each round explores for `explore` cycles, trains a candidate from every attempt so far, evaluates both versions for `eval` cycles, each version's kth cycle from the same prescribed scene and look noise, and keeps the candidate only when its stack rate is higher, or on a tie its share of placed steps. Every candidate takes a fresh version and is uploaded as `v<N>.json`, its description saying whether it was kept, beside `bundles.tar.gz`.

```bash
uv run antioch scenario run lrmate_improve --set rounds=2 --set explore=20 --set eval=10 --set seed=7 --timeout 3h --no-stream --session SESSION_ID
uv run antioch scenario download RUN_ID --artifact vN.json -o outputs/improve
uv run python -m robot_loop.cmd.sync_sim RUN_ID
```

A kept version goes into `policies/` under the next free number in a pull request, with the run id and each round's two stack rates.

## Training and evaluating the network policy

Whoever holds a free Antioch login runs these from the repo root, on one warm session for the whole sitting.

0. Start the session. It prints its id, and the first run on it waits about five minutes for its first camera frame.

   ```bash
   uv run antioch session new --idle-timeout 45m
   ```

1. Train. `rl_train` takes `episodes` (default 3000), `batch` (episodes per update, default 64), `seed` (default 1), `version` (the version it saves, default 1) and `test` (test episodes for each policy, default 300) and `camera` (`servo`, the default, for the starter kit servo's 8 to 12 mm marker bias, or `look` for the look pipeline's 1.3 mm noise and no bias). A full run takes about 30 to 45 minutes. A smoke run with `--set episodes=130 --set test=20` takes a few minutes.

   ```bash
   uv run antioch scenario run rl_train --set episodes=3000 --set seed=1 --timeout 1h --no-stream --session SESSION_ID
   ```

2. Fetch the policy and the training curve, and copy `v1.pt` and `v1.json` into `policies/`.

   ```bash
   uv run antioch scenario download RUN_ID --artifact v1.pt --artifact v1.json --artifact curve.json -o outputs/rl
   ```

3. Evaluate on the full arm. `rl_stack_eval` takes `cycles` (default 10), `seed` (default 1), `policy` (a network policy file, or `untrained` for a smoke run), `tables` (table policy files to compare in the same run, separated by commas), `speed` (default 5) and `camera` (`servo` or `look`, as for `rl_train`). Each cycle takes about a minute per version. The policy files must be in your local `policies/` folder, which every run syncs. `--set` turns a comma into a grid of runs, so pass more than one table policy with `--rows`. To set it beside the table policy evals, use seed 7 and 30 cycles:

   ```bash
   uv run antioch scenario run rl_stack_eval --rows '[{"seed": 7, "cycles": 30, "policy": "policies/v4.json", "tables": "policies/v2.json,policies/v3.json"}]' --timeout 75m --no-stream --session SESSION_ID
   ```

4. Release the session once its last run ends.

   ```bash
   uv run antioch session release SESSION_ID
   ```

5. Open a pull request with `policies/v1.pt` and `policies/v1.json`. Put the run ids, the training curve and both versions' stack rates in its description.
