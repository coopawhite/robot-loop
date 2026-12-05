# sim/

Antioch scenarios for the LR Mate cell. Antioch calls them, so they are entry points like `robot_loop/cmd/`: each one builds the simulated arm from `robot_loop/adapters/isaac/`, drives it through `robot_loop/application/`, and records checks with `run.check`.

## Rules

- Keep scenarios to wiring and checks. The simulated arm lives in `robot_loop/adapters/isaac/`, and the attempt loop in `robot_loop/application/`.
- Import Isaac Sim and Antioch modules inside the scenario function, so tests and discovery work on a laptop.
- Ask Cooper before running anything on Antioch. The account has one session at a time, runs under his login and is watched by the organisers. Release the session as soon as a check finishes.
- `docs/specs/sim.md` lists each scenario and the checks it must pass.

## Reinforcement learning

`sim/rl.py` holds two scenarios. Whoever holds a free Antioch login runs them from the repo root, and releases the session afterwards with `uv run antioch session release ID`.

`rl_train` trains the network policy on fast one-step stack episodes and tests it against version 0. Its parameters are `episodes` (default 3000), `batch` (episodes per update, default 64), `seed` (default 1), `version` (the version it saves, default 1) and `test` (test episodes for each policy, default 300). A full run takes about 30 to 45 minutes, and a smoke run with `episodes=130` takes a few minutes.

```bash
uv run antioch scenario run rl_train --set episodes=3000 --set seed=1 --no-stream
uv run antioch scenario download RUN_ID --artifact v1.pt --artifact v1.json --artifact curve.json -o outputs/rl
```

`rl_stack_eval` runs the full arm through stack and unstack cycles with version 0 and with a network policy, each cycle from the same layout and camera error. Its parameters are `cycles` (default 10), `seed` (default 1), `policy` (a policy file such as `policies/v1.json`, or `untrained`) and `speed` (default 5). Each cycle takes about a minute per version. The policy file must be in your local `policies/` folder, which every run syncs.

```bash
uv run antioch scenario run rl_stack_eval --set cycles=10 --set policy=policies/v1.json --no-stream
```
