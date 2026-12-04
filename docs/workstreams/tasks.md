# Task layer

Repo `coopawhite/robot-loop`. Read `AGENTS.md`, `robot_loop/domain/AGENTS.md`, `docs/decisions.md` (the task is written and the skill is learned) and `docs/specs/architecture.md`.

## Goal

A task is a function in `robot_loop/domain/tasks.py` that takes the blocks the cameras see and returns the next block and target, or `None` when the goal is met. `robot_loop/cmd/run_robot.py`, `robot_loop/cmd/run_fake.py` and the sim batch take `--task NAME` and run it, alternating a task with its reset task in unattended runs.

## Steps

1. Add `robot_loop/domain/tasks.py` with `shuffle` (today's behaviour), `sort_by_colour` and `scatter`, `stack_by_size` (brick 2x4, then brick 2x3, then cap 2x2, at 38.4 mm per course) and `unstack`, and a `TASKS` registry keyed by name.
2. Give `Target` a `surface` height in millimetres, and make the place height `surface` plus the block's height. Teach the judge to call a block that ends more than 5 mm above its expected top `not_seated`.
3. Key policy corrections by block kind and level, keeping kind-only corrections as the fallback.
4. Add `task` and `step` to `Episode`, the bundle, the MCAP metadata and the `robot.episodes` schema. Schema changes go through `scripts/cloudflare/setup.sh streams`; coordinate that with the data workstream.
5. Test each task as a pure function with scenes built in the test, and test a stack-then-unstack cycle against the pretend arm.

## Owns

`robot_loop/domain/tasks.py`, `robot_loop/domain/model.py`, `robot_loop/domain/judge.py`, `robot_loop/domain/policy.py`, `robot_loop/domain/learn.py` (with the learning workstream), the run loops in `robot_loop/application/` and the task options in the commands. Open a pull request for each change, mark it ready and squash-merge it.

## Report

The tasks available, the task-level numbers each one records, and a stack cycle's log from the pretend arm.
