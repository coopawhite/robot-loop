# sim/

Antioch scenarios for the LR Mate cell. Antioch calls them, so they are entry points like `robot_loop/cmd/`: each one builds the simulated arm from `robot_loop/adapters/isaac/`, drives it through `robot_loop/application/`, and records checks with `run.check`.

## Rules

- Keep scenarios to wiring and checks. The simulated arm lives in `robot_loop/adapters/isaac/`, and the attempt loop in `robot_loop/application/`.
- Import Isaac Sim and Antioch modules inside the scenario function, so tests and discovery work on a laptop.
- Ask Cooper before running anything on Antioch. The account has one session at a time, runs under his login and is watched by the organisers. Release the session as soon as a check finishes.
- `docs/specs/sim.md` lists each scenario and the checks it must pass.
