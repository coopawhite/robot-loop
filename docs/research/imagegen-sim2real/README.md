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

Round 3 added 1,250 frames (about US$52), so the experiment comes to about 1,500 edits and US$64 in all. Round 2 brought the total to about 230 edits and about US$11 (`spend.py`), plus about 75 throughput-test edits at quality low (about US$1.50), so about US$12.50 in all. Round 1 was about 160 edits, all on `gpt-image-2.6-*`: 125 sunburst medium, 24 sunburst high and 12 flare medium. That is about US$6.60 at gpt-image-1.5's published token rates, about $0.04 an edit; the 2.6 price list was not available. There were also 50 judge calls to `gpt-6.2-sol`. The key's limit is 20 input images a minute.

## Round 2: making the AI frames geometry-safe

Paul asked to keep going. The finding that changes the reading of everything above: **the "shift from raw" metric has a floor of about 1.3 mm, even for pixels that are geometrically exact.** It compares `look` with sim-tuned bands on the render against `look` with the real bands on a repainted frame. `look`'s brick fit depends on colour, so the two disagree even when nothing has moved. Recolouring the raw render with worker C's Lab `calibrate()`, with no AI at all, scores a median 1.39 mm, p90 4.13 mm, with 23 of 71 bricks moved more than 2 mm. That is no better than p3.

So geometry is now measured without `look`. `edges.py` registers each sim brick's outline to the frame's edges by chamfer and gives the offset in sheet mm. On the geometry-exact recolour it reads a median 0.0 mm and p90 1.45 mm (8 of 151 bricks over 2 mm), which validates it.

Each label is judged by its error against truth: `bias.py` gives the signed mean, median and p90 per kind, and the extras. All rows are 30 episodes (60 frames, 151 bricks), with bricks off the sheet dropped.

| Variant | Edge shift median / p90 | Khaki found, bias (x, y), median / p90 vs truth | Yellow found, median / p90 vs truth | Extra |
|---|---|---|---|---|
| Raw render (sim bands) | exact | 23/30, (+0.6, +2.5), 1.19 / 3.14 mm | 51/56, 1.91 / 4.04 | 0 |
| Recolour only, no AI (`calibrate`) | 0.0 / 1.45 | 24/30, (+1.3, +3.7), 3.87 / 6.51 | 54/56, 2.61 / 4.27 | 1 |
| Recolour only, `calibrate_tight` | | 24/30, (+1.1, +3.2), 3.44 / 6.64 | 54/56, 2.77 / 4.35 | 2 |
| p3 | 1.23 / 3.52 | 11/30, (+1.2, +5.0), 1.51 / 12.5 | 55/56, 1.64 / 5.12 | 7 |
| 2. p3 + `calibrate` | | 26/30, (+0.4, +3.1), 1.66 / 5.76 | 55/56, 2.56 / 5.22 | 15 |
| 3. Paste-back + `calibrate_tight` | exact on the sheet | 27/30, (−0.7, +3.1), 1.85 / 18.6 | 55/56, 1.39 / 5.51 | 11 |
| 4. Per-brick registration | 0.0 / 0.0 (148/151 exact) | 10/30, (+0.8, +3.2), 2.07 / 4.54 | 55/56, 1.38 / 5.52 | 6 |
| 4. Registration + `calibrate_tight` | 0.84 / 1.63 | 28/30, (−0.6, +2.1), 1.55 / 18.7 | 55/56, 1.51 / 6.23 | 13 |

1. **The filter** (every brick within 0.7 mm of the raw render's `look`, none lost or added) keeps 0 of 30 episodes. The bar is below the vision's own noise: the same render plus σ=2 sensor noise passes only 4 of 30. At 1.5 mm it keeps 2, at 2.0 mm 5. `look` reads both cameras together, so the filter works per episode.
2. **Colour fix.** C's `calibrate()` recovers khaki, but it repaints a dilated mask and leaves a brick-coloured fringe on the sheet, which `look` reads as 15 extra bricks. `calibrate_tight` in `post.py` moves colour only inside the eroded masks and feathers the edge by 1 px. That trims the shift (1.39 to 1.23 mm) but not the error vs truth. Recoloured sim pixels read about 3 mm off truth for khaki whatever the fringe.
3. **Paste-back** puts the sim's sheet and bricks back over the AI frame. Geometry is exact on the sheet, but the AI's own bricks show through around the pasted ones and give extras on the sheet. Dropping bricks off the sheet doesn't remove those.
4. **Per-brick registration** (`reg.py`) warps each brick's neighbourhood back by its chamfer offset. It puts 148 of 151 bricks exactly on the sim outline. Without recolouring, khaki is still lost; with `calibrate_tight` it is found 28 of 30 times, at a median 1.55 mm, but with a few wild khaki fits (p90 18.7 mm) and 13 extras.
5. **The model and the prompt** (`gen5.py`, 10 episodes; p3 on the same episodes is 1.08 / 2.53 mm edge shift):
   - The render's edge map as an extra reference: 1.91 / 7.51 mm, and the frames come out stylised.
   - Tiled, with the sheet crop edited at 2x more resolution: 5.79 / 9.02 mm, because the model re-frames the crop.
   - Two references stitched into one image: 1.68 / 4.14 mm (6 episodes, against 1.18 / 2.57).
   - Quality high was no better (p3h above). There is no edit-strength control on gpt-image-2.x, and 2.6-sunburst is the newest model.

The +y bias is mostly the sim batch's own: the raw render already reads khaki +2.5 mm in y. The recolour adds about 1 mm.

**Where this leaves it.** Registration makes the geometry exact, so the image model is no longer the blocker. What remains is `look` on repainted bricks: khaki needs a recolour to be found at all, and the recoloured khaki gives a few fits far off truth and some extra bricks. Training on p3reg+calibrate_tight would need those episodes dropped. Filtering against truth (possible in the sim) would bias the error distribution, so it isn't a fair fix.

### Throughput

Image edits return no `x-ratelimit-*` headers. The 429 text names an "input-images per min" limit of 20, but measured throughput is higher:
- 1 image per call, 10 parallel: 29 calls a minute, with no 429s.
- 3 images per call, 10 parallel: 20 calls a minute.
- 3 images per call, 20 parallel: 26.6 calls a minute, with 149 429s retried along the way.

Each call takes 18 to 25 s, so the 7 a minute of round 1 came from running only 2 or 3 workers. `/v1/batches` accepts both `/v1/images/edits` (base64 `images`) and `/v1/images/generations`; a 2-item test of each was still `in_progress` after 5 minutes.

## Round 3: a policy from AI frames (v20, #288)

- **Colour fix (`fix.py`).** Inside the render's brick masks (eroded 1 px, feathered 1 px), hue is set to 17. Saturation and brightness are rescaled from their 5th to 95th percentile into the middle of the real bands: khaki S 55–95, V 95–160; yellow S 150–235, V 160–245. The AI's shading stays, and the colour is guaranteed to sit inside `vision.BANDS`.
- **The wild fits** were khaki two-brick towers fitted one level low, about 33 mm off through parallax. The raw render does this too.
- **The rule (no truth).** Drop a translated brick when a raw-render brick of the same kind (sim-band `look`) within 40 mm disagrees on its level or sits more than 4 mm away.
- **Result on f24b** (30 episodes), registration + band fix + rule:
  - khaki 25/30, bias (+0.1, +3.4) mm, median 1.38, p90 4.13 mm (without the rule, p90 18.7);
  - yellow 48/56, median 1.05, p90 3.33 mm (the raw render with sim bands is 1.91 / 4.04);
  - 9 extras.
- **Full run.**
  - Before frames: p3 for all 638 marker-era attempts v18 used, 1,276 frames at 10 workers, about 8 to 10 a minute because of 429s. One frame was refused by the safety system, so `photoreal` now skips refused frames.
  - After frames: the render with the band fix (no AI).
  - `pipe.py` builds the frames. `relab.py` (8 shards) relabels 552 of them with B's `relabel()`; 86 skipped because the picked brick wasn't seen.
  - Picked brick from truth, median per shard: khaki 0.9 to 1.3 mm as `look` saw it, against 1.6 to 2.9 mm as the sim logged it.
- **5-fold held-out `real_check`** (`cvai.py`, 87 landed real steps), mean mm from the right pick correction and the steps moved toward it:

| Policy | khaki | yellow |
|---|---|---|
| v0 | 5.19 (0/53) | 6.90 (0/34) |
| v18 | 5.00 (25/53) | 6.95 (16/34) |
| v18 recipe, held out | 5.04 (24/53) | 6.97 (15/34) |
| **AI recipe (v20), held out** | **4.80 (32/53)** | **6.91 (19/34)** |
| Real only | 4.79 (26/53) | 6.90 (0/34) |

v20 is trained with `train --picks-only --base policies/v0.json` on the 552 relabelled sim attempts and the 235 real ones. It beats v18 on both kinds and is #288.

## What might work instead

- Let the model change only the surroundings, and keep the sim's bricks recoloured into the real bands by a plain colour transform. Geometry is then exact by construction, but the bricks carry none of the real cell's look. Of everything in the frame, `look` reads only the sheet and the bricks.
- Measure the real camera error directly, as `calibration/vision_noise.json` already does, rather than learning it from generated pixels.

## Files

- `measure.py` scores one folder of translated frames per episode: markers, camera pose, bricks against the raw render, the truth and the reference shots. `summ.py` turns those scores into the tables.
- `scale.py` fits translated marker corners to raw ones. `null.py` is the vision-jitter baseline.
- `edges.py` is the outline registration geometry measure. `bias.py` gives the signed error vs truth per kind. `post.py` holds `calibrate_tight` and the recolour and paste-back post-processing, using worker C's `fallback.py` on the C worker's branch. `reg.py` is per-brick registration, `gen5.py` the edge-map and tiled variants, and `par.py` the throughput test.
- `stats.py` holds the colour statistics, `judge.py` the blind test, `masks.py` the edit masks, `grid.py` the pitch grid, `realcheck.py` `look` on real frames, and `spend.py` the cost tally.
