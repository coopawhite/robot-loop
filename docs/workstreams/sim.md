# Sim

Read `AGENTS.md`, `sim/AGENTS.md`, `docs/specs/sim.md`, `docs/specs/stacking.md` and the Antioch skills in `.agents/skills/`.

## Before anything

Ask Cooper before any Antioch session or scenario run, and tell him how many runs and roughly how long. Release the session as soon as each check finishes.

## Goal

Sim batches of stack and unstack runs use the same task, judge and policy file as the real arm, and their steps reach R2.

## Steps

1. Load the four block meshes from `vendor/lr_mate_starter/cell_model/blocks/` in place of boxes, with colliders between the blocks and the table. The arm keeps passing through everything, and a held block follows the cup.
2. Place the sim cameras from `calibration/cameras/`, at 1920 x 1080 with the C920 lens.
3. Make `randomise` put all four blocks on random free spots, with randomised lighting and a few millimetres of camera error.
4. Run the stack task through the sim batch, and sync it with `robot_loop/cmd/sync_sim.py RUN_ID`.
5. Report the stack rate and the step success at each level for version 0. These are the numbers the arm is compared against.

## Owns

`sim/`, `robot_loop/adapters/isaac/`, `robot_loop/cmd/sync_sim.py`, `Dockerfile` and `antioch.example.yaml`.

## Report

Run ids, stack runs per batch, and the stack rate per policy version in the sim.
