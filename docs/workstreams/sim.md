# Simulation

Repo `coopawhite/robot-loop`. Read `AGENTS.md`, `sim/AGENTS.md`, `docs/specs/sim.md` and the Antioch skills in `.agents/skills/`.

## Before anything

Ask Cooper before starting any Antioch session or scenario run, and tell him how many runs and roughly how long. Release the session as soon as each check finishes.

## Goal

Simulated batches run the same task and policy as the real arm, and their attempts reach R2 through `robot_loop/cmd/sync_sim.py`.

## Steps

1. The Antioch image installs `mcap` in the `Dockerfile`. Check the first batch's bundles include `episode.mcap`.
2. Run `lrmate_batch` with the task the team chose once the task layer lands, with the hidden camera error and block randomisation, and sync it with `robot_loop/cmd/sync_sim.py RUN_ID`.
3. Use simulated batches to test new tasks and policy versions before they reach the arm, never to replace real attempts.

## Owns

`sim/`, `robot_loop/adapters/isaac/`, `robot_loop/cmd/sync_sim.py`, `Dockerfile`, `antioch.example.yaml`. Open a pull request for each change, mark it ready and squash-merge it.

## Report

Run ids, attempts per batch, and success per policy version in simulation.
