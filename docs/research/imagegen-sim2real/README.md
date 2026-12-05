# Photoreal sim frames from an image model

The question was whether we could give Antioch's flat grey renders the look of the real cell by having an OpenAI image model repaint them, using real photos of the cell as references, and then train on what `look` sees in the repainted frames. The repainted frames look real. They don't keep the bricks where they were well enough to train on.

**Verdict: don't use this for training.** The model moves bricks by a median 1.3 mm (p90 4.1 mm) and loses about two thirds of the khaki bricks. That model-made error is as large as the 1 to 2 mm camera error the policy is supposed to learn. The relabel-and-train step was not run.

## Setup

- Sim frames: the `before-cam_a` and `before-cam_b` frames of Antioch `lrmate_batch` run `f24bbdba6d7a4fcaa6aa632b25a3db9f`, 640x360, with the true brick poses in each bundle. This batch ran without `see=true`, so its render colours sit outside `vision.BANDS`. Its raw frames are therefore read with sim-tuned bands (`SIM_BANDS` in `measure.py`).
- Real frames: 60 `before` frame pairs from `raw/robot/` in R2, from the 5 Dec runs, also 640x360.
- Model: `gpt-image-2.6-sunburst`, the newest image model on the key, through `images.edit`. Each call sends the render plus two real shots from the same camera, uses quality `medium`, and asks for 1280x720 output (exactly 2x).
- `robot_loop.cmd.photoreal` makes the frames. The prompt is `sim2real.PROMPT` (variant p3). `measure.py` scores them: main's `look` on translated frames at commit `6177137`, which includes #273.
- Images are in `robot-loop_data/imagegen/` (not in git). The grid is `robot-loop_data/pitch/sim2real-imagegen.png`.

## Variants tried (6 episodes, 12 frames each)

| Variant | Translated bricks found | Khaki found | Shift from raw, median / p90 | Moved >2 mm | Lost / added |
|---|---|---|---|---|---|
| p1, first prompt | 11/15 | 0/4 | 1.18 / 2.07 mm | 3 | 4 / 0 |
| p2, "pixel for pixel" | 11/15 | 0/4 | 1.27 / 2.34 | 2 | 4 / 0 |
| p2, empty-sheet reference | 11/15 | 0/4 | 1.85 / 2.81 | 4 | 4 / 1 |
| p2, quality high | 12/15 | 1/4 | 2.08 / 3.04 | 6 | 3 / 2 |
| p2 on `gpt-image-2.6-flare` | 10/12 | 3/4 | 2.29 / 11.1 | 7 | 2 / 4 |
| p2, mask over sheet and bricks | 5/15 | 2/4 | 1.67 / 2.50 | 2 | 10 / 2 |
| **p3, brick colours given as RGB** | 12/15 | 1/4 | 1.39 / 2.20 | 3 | 3 / 0 |
| p3, quality high | 10/15 | 1/4 | 1.15 / 2.81 | 3 | 4 / 2 |

p1 also reframed one frame (a 25 px shift and a 17 mm change in where the camera looks); later prompts stopped that. The masked edit keeps the render's bricks, which then fall outside the real bands, so `look` loses them. Flare copies more from the references.

## Geometry fidelity: p3, 30 episodes, 60 frames

| | Raw render vs truth | Translated vs truth |
|---|---|---|
| Bricks found | 74/86 | 66/86 |
| Khaki found | 23/30 | 11/30 (9/30 with #272's khaki bands, and 15 false bricks) |
| Yellow found | 51/56 | 55/56 |
| Median error | 1.75 mm | 1.64 mm |
| p90 error | | 6.3 mm |

Raw compared with translated, per brick seen in both:

| | Image model (p3) | Vision jitter (same render plus σ=2 noise) |
|---|---|---|
| Median shift | 1.33 mm | 0.60 mm |
| p90 shift | 4.06 mm | 1.78 mm |
| Moved >2 mm | 21/60 (35%) | 5/67 (7%) |
| Lost / added | 14 / 13 | 7 / 2 |

Marker sheet and camera:

- The output is the render at 2x: the scale is 0.9998 (range 0.991 to 1.007), the offset a median 0.3 px and at most 7 px at 1280, and the residual 0.9 px.
- No invented markers. 65 sheet markers became unreadable and 43 became readable that weren't before, and every one of those sits where the sheet layout puts it.
- Marker corners moved a median 1.7 px (max 4.4 px) at 1920x1080.
- `camera_pose`'s fit moves where the camera looks by a median 1.0 mm (max 3.7 mm). The fitted position moves 7.6 mm, mostly along the line of sight.
- The model keeps the sim's arm and brick layout rather than copying the reference photos (see the grid), but within that layout it redraws each brick a millimetre or more off.

## Realism

| Set | Lightness L | Spread | a | b | Colourfulness | Sharpness |
|---|---|---|---|---|---|---|
| Raw render | 201 | 38 | 0.1 | 3.8 | 32 | 526 |
| Translated p3 | 85 | 56 | 8.3 | 10.5 | 46 | 415 |
| Real | 89 | 66 | 5.7 | 6.5 | 47 | 496 |

Median per frame, at 640x360. The translated frames match the real ones in light and colourfulness; they are a little warmer and softer.

- Blind test: `gpt-6.2-sol` picked the real photo in 27 of 30 shuffled pairs (translated against real), and in 20 of 20 for raw against real. It still tells them apart, mostly from the sim's arm and plate.
- At this resolution `look` finds 152 of the 184 bricks the arm's full-size look reported in the real frames (83%), with 55 extras. On translated frames it finds 77%, and 98% of yellow but only 37% of khaki.

## Spend

About 160 edits, all on `gpt-image-2.6-*`: 125 sunburst medium, 24 sunburst high and 12 flare medium. That is about US$6.60 at gpt-image-1.5's published token rates, about $0.04 an edit; the 2.6 price list was not available. There were also 50 judge calls to `gpt-6.2-sol`. The key's limit is 20 input images a minute.

## What might work instead

- Let the model change only the surroundings, and keep the sim's bricks recoloured into the real bands by a plain colour transform. Geometry is then exact by construction, but the bricks carry none of the real cell's look. Of everything in the frame, `look` reads only the sheet and the bricks.
- Measure the real camera error directly, as `calibration/vision_noise.json` already does, rather than learning it from generated pixels.

## Files

- `measure.py` scores one folder of translated frames per episode: markers, camera pose, bricks against the raw render, the truth and the reference shots. `summ.py` turns those scores into the tables.
- `scale.py` fits translated marker corners to raw ones. `null.py` is the vision-jitter baseline.
- `stats.py` holds the colour statistics, `judge.py` the blind test, `masks.py` the edit masks, `grid.py` the pitch grid, `realcheck.py` `look` on real frames, and `spend.py` the cost tally.
