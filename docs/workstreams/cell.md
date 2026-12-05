# Cell

Read `AGENTS.md` and `docs/specs/stacking.md`.

## Goal

The block facts, the CAD meshes and the camera files exist, and the sim, the real arm and the fake arm all read them.

## Steps

1. Add the CAD files, their USD meshes and `blocks.json` under `vendor/lr_mate_starter/cell_model/blocks/`, with the loader `robot_loop.adapters.block_file.load()` and `BlockKind` in `robot_loop/domain/model.py`.
2. Add `calibration/cameras/<name>.json` for each C920, the loader `robot_loop.adapters.robot.cameras.load`, `robot_loop.domain.camera.lift`, and the `camera_pose` and `camera_lens` commands. The default lens is the C920 at 1920 x 1080 with fx and fy about 1359.
3. Lock the focus when a camera opens in `robot_loop/adapters/robot/body.py`.
4. Add `plate_z` to `Calibration`.

Land `BlockKind` first, because the stack stream also edits `model.py`.

## Owns

`vendor/lr_mate_starter/cell_model/blocks/`, `calibration/cameras/`, `robot_loop/adapters/block_file.py`, `robot_loop/adapters/robot/cameras.py`, `robot_loop/adapters/robot/calibration.py`, `robot_loop/adapters/robot/body.py`, `robot_loop/domain/camera.py`, and the camera commands.

## Report

The block names and sizes, each camera's pose, and how far `look` was off on a measured block.
