---
name: sim-keeper
description: Use when asked to keep the Antioch simulations running, babysit sim runs, or turn finished sim runs into data and candidate policies for robot-loop.
---

# Simulation keeper

Keep the team's one Antioch session busy with `lrmate_batch` runs and turn each finished run into a candidate policy. The contract is `docs/specs/agents.md`; the data layout is `docs/specs/data.md`.

Run these from the repo root. Every command that reads attempts takes `--from basin` (the tables, the default), `--from r2` (the raw bundles) or `--from local --root DIR`. Use `--from r2` while Basin SQL is unavailable.

Loop every few minutes:

1. `uv run antioch scenario list`. If a run is queued or running, wait.
2. If the newest run errored, read `uv run antioch scenario logs RUN_ID`. Fix a clear, small cause in `sim/` and resubmit. Otherwise post the run's console link and the error line to the team and stop.
3. If the newest run passed, check that its attempts have arrived: `uv run python -m robot_loop.cmd.report --since RUN_START_TIME` lists a `sim` row for the policy version you submitted. If not, wait a couple of minutes and check again.
4. Run `uv run python -m robot_loop.cmd.train`. It weights real attempts 1.0 and simulated and fake ones 0.2, and writes `policies/v<n>.json`. Then run `uv run python -m robot_loop.cmd.report` for the pull request body.
5. Commit the candidate policy on a branch named `sim/RUN_ID` and open a draft pull request whose body is the report's output and the run link.
6. If nothing is queued, submit the next batch: `uv run antioch scenario run lrmate_batch --no-stream --detach`.
7. If the queue has been empty for 15 minutes, release idle sessions with `uv run antioch session release SESSION_ID`.

Never merge, never promote a policy to the robot, and never touch `robot_loop/adapters/robot/`.
