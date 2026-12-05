# Sim

Owner: Paul. Read `AGENTS.md`, `sim/AGENTS.md`, `docs/specs/sim.md`, `docs/specs/stacking.md` and the Antioch skills in `.agents/skills/`. Then read the measured cell in `vendor/lr_mate_starter/event_2026-12-05/`: `README.md`, `cell/README_CELL.md` and `cad/README_CAD.md`.

## Before anything

Ask Cooper before any Antioch session or scenario run, and tell him how many runs and roughly how long. Release the session as soon as each check finishes. Runs go to the team's project in the committed `antioch.yaml`: sign in with `uv run antioch auth login` and `uv run antioch auth switch --org org_HnzN6KJUhcYpReO2`, start your own session with `uv run antioch session new`, and change `antioch.yaml` only in a pull request.

## Goal

The sim matches the real cell closely enough that a policy's stack rate in the sim predicts its stack rate on the arm. It runs the same task, judge and policy file as the real arm, and its steps reach R2.

## Steps

1. Build the stage from the measured cell rather than the older starter pack. Reference `cell/usd/cell.usda` for the plate, the sheet and cameras A and B, and import `cell/urdf/lrmate200ic5l_cell.urdf`, whose cup tip is 250.283 mm below the flange. Read every number from `cell/cell_measured.json` rather than retyping it. Check the sim's camera pictures against `cell/validation/overlay_A.png` and `overlay_B.png`.
2. Match the controller. PR[21] is the cup tip on the sheet, at WORLD z -325. Heights are measured above it. The TOUCH2 box is x -510 to 160, y 150 to 745, height 0 to 500 and angle ±90, and the controller refuses anything outside it. The box is coarse. By the reach model the arm reaches about 620 mm above the sheet at its centre and at least 500 mm everywhere on the A3 sheet, but only about 320 mm at the far -X corner near the cart handle (X -450, Y 690). The controller refuses an unreachable target with MOTN-018 and no motion. Whether a 300 mm hover clears the cameras and the light frame has not been checked yet. Move timing is about 1.07 s per move plus 0.027 s per mm.
3. Load the four challenge blocks from `cad/parts/<part>/<part>.usda` with their convex collision pieces, masses and colours from `cad/parts.json`. Use a contact offset of about 0.2 mm so that stacked bricks seat instead of jamming. The blocks collide with each other and the plate, and a held block follows the cup.
4. Texture the sheet with its ArUco markers, and render the C920 views at 1920 x 1080. Make the sim's `look` run the same vision code as the real arm on those pictures, instead of returning the true pose plus noise. Until the perception stream's vision finds the bricks, keep the true-pose `look` as a fallback behind one option.
5. Set the cup rule in `robot_loop/adapters/isaac/touch.py` from the suction tests on the measurements form: the 42 mm lip, the cup room and whether a stud top holds.
6. Randomise from `cell/noise_model.json`. The real pick error before correction is 8 to 12 mm, so the camera error is in that range.
7. Make `randomise` put the four blocks on random free spots. Run stack and unstack runs through the sim batch with version 0, and sync them with `robot_loop/cmd/sync_sim.py RUN_ID`.

## Owns

`sim/`, `robot_loop/adapters/isaac/`, `robot_loop/cmd/sync_sim.py`, `Dockerfile` and `antioch.yaml`. The camera files in `calibration/cameras/` and `blocks.json` belong to the cell stream; ask it for changes.

## Report

Run ids, the overlay check, and the stack rate and step success at each level for version 0 in the sim.
