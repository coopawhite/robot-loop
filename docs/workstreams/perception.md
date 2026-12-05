# Perception

Read `AGENTS.md`, `docs/specs/stacking.md` and `robot_loop/adapters/robot/vision.py`.

## Goal

`look` finds all four blocks on the real cameras, names each one from `blocks.json`, and reports its x and y to within 5 mm and its top to within 5 mm.

## Steps

1. Get a set of pictures from each real camera: the empty sheet, each block alone, and a two-block stack. Ask Alastair, or add a `--save DIR` option to `look` that writes one full-size frame per camera. Reading the webcams is fine; never talk to the controller. Commit a few of these pictures as test fixtures.
2. Find the blocks without relying on colour, because off-white blocks sit on a white sheet. One way is to subtract a picture of the empty sheet from each camera; another is to use edges. Then name each block from its footprint and colour, where off-white is bright with low saturation and khaki is a faintly yellow tan.
3. Correct each outline for height with `robot_loop.domain.camera.lift`. Measure the top by finding the height at which two cameras agree on the block's position.
4. Test against the fixtures, with the true positions measured on the sheet.

## Owns

`robot_loop/adapters/robot/vision.py`, `robot_loop/cmd/look.py`, `tests/test_vision.py` and the test pictures.

## Report

The error in x, y and top for each block on the real fixtures.
