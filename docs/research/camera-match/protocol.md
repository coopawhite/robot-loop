# Matching the two recorded cameras

Use the first 640 × 360 frames from cam_a and cam_b in Alloy episode c85967afa80a4a0aa416d3cc5adf0d8e, a physical stack episode. Run the existing two-view brick detector on saved frames resized to its native input size. Place the four resulting model bricks, park the simulated arm and keep these positions for all material comparisons. These inferred positions carry perception error. Each camera's recorded focal lengths, principal point, distortion and pose agree with the repository calibration at the recorded scale.

Save original 1920 × 1080 Isaac JPEGs. Reduce them to 640 × 360 by area averaging for comparisons. Detect DICT_4X4_50 sheet IDs 0–23. Report the common detected IDs, RMS Euclidean pixel error for corresponding corners, and RMS for the four sheet corners extrapolated from the detected homographies. An empty common set has undefined RMSE. The independent camera B reference from episode b0e9497dc29c4407ac6df995964f25f5, frame zero, shows a tower and no visible operator. Compare only its fixed-sheet geometry with corresponding visible IDs unless rendering its separate layout.

For colour, use 7 × 7 pixel windows at projected brick-top centres and bare paper points beside visible tags. Use three fixed bare-steel windows per camera. Compute median RGB in each region and mean absolute error over the three channels. These values depend on illumination and visibility. Raw physical reference frames and side-by-side comparisons stay on the local machine. The rendered JPEGs, measured poses, calibrated artwork and aggregate measurements are sufficient for the cloud run and repository evidence.

To reproduce the comparison, place the original saved Alloy frame-zero JPEGs under `REFERENCES/EPISODE_ID/cam_a-0.jpg` and `cam_b-0.jpg` as listed in `reference-sha256.json`. Run the following in the matching Git revision from the repository root.

```sh
UV_FROZEN=1 uv run antioch scenario download RUN_ID --output runs/camera-match/RUN_ID
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/camera-match/measure.py REFERENCES runs/camera-match/RUN_ID --comparison runs/camera-match/side-by-side.jpg
```

The [results](results.md) identify the run and material changes. Each run's metadata records the exact Antioch revision, source bundle and SHA-256 hashes of its original JPEGs.
