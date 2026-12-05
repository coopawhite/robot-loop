# Stack task

Read `AGENTS.md`, `robot_loop/domain/AGENTS.md`, `docs/specs/stacking.md` and `docs/specs/architecture.md`.

## Goal

Every body runs stack and unstack runs through one loop, and the fake arm builds a tower with version 0.

## Steps

1. Land the contract first, within 45 minutes: `Target.surface`, the `task`, `level` and `stack_id` fields on `Episode`, and `robot_loop/domain/stack.py` with `Step`, `next_step` and `next_unstack`. Make the fake arm's path work end to end, even if it is crude.
2. Make the place height `surface` plus the block's body height, and apply the policy's `press`.
3. Teach the judge the stacking rules in the spec, including a block resting on its studs.
4. Key place corrections by `name@level` in `robot_loop/domain/policy.py`, and update `docs/specs/policy.md`.
5. Add `--task stack` and `--task unstack` to `run_fake`, `run_robot` and the sim batch. Unattended runs alternate a stack run with an unstack run, keep `placed` across steps, and pause for a reset when a needed block isn't seen.
6. Make the fake arm hold four blocks from `blocks.json`, stack them and report tops, so that a full cycle runs without hardware.
7. Add `task`, `level` and `stack_id` to the bundle and MCAP metadata. Tell the learning stream before changing the `robot.episodes` schema.

Rebase on the cell stream's `BlockKind` change in `model.py` as soon as it lands.

## Owns

`robot_loop/domain/stack.py`, `robot_loop/domain/model.py` (except `BlockKind`), `robot_loop/domain/moves.py`, `robot_loop/domain/judge.py`, `robot_loop/domain/policy.py`, `robot_loop/domain/bundle.py`, `robot_loop/domain/mcap_episode.py`, `robot_loop/application/`, `robot_loop/adapters/fake/`, `robot_loop/cmd/run_fake.py`, `robot_loop/cmd/run_robot.py`, and their tests.

## Report

The pull request for the contract, the time it landed, and a stack and unstack cycle's log from the fake arm.
