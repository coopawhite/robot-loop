# Realism of translated sim frames, and fallbacks that keep geometry

Worker C's half of the sim-to-real image experiment. The questions: how real do sim frames look after the full-frame image edit (p3), and can a variant that never moves the sheet, bricks or arm do as well?

## Sets

| Set | Frames | What it is |
|---|---|---|
| raw | 19 sim episodes, 38 frames | `sim_f24b_x` before-frames as Isaac rendered them |
| p3 | 30 episodes, 60 frames | A's best full-frame edit, `gpt-image-2.6-sunburst` at medium |
| a | 5 episodes, 10 frames | masked edit: the model repaints only the surroundings, then the render's sheet, bricks and arm are pasted back pixel for pixel and recoloured (see below) |
| b | 5 episodes, 10 frames | composite: the render's sheet, bricks and arm pasted over a real frame of the same camera, warped by the sheet homography; one image-model pass on the composite is used only as a smooth colour gain on the pasted pixels; then recoloured |
| b0 | 40 episodes, 80 frames | b without the image model: composite plus recolouring, no API call |
| real | 36 hand-labelled pairs (`real_labels.json`), plus 30 more R2 pairs for colour statistics and the blind test | robot `before` frames from R2 |

Recolouring (`fallback.py cal`) moves each brick colour's pixels in Lab to the mean and spread of the real khaki and yellow bricks. The real bricks are the coloured pixels on the sheet in 30 R2 frames, split by k-means. It also shifts the sheet towards the real paper's white, in proportion to each pixel's lightness. It never moves a pixel. Background frames for b and b0 are real frames with the gripper out of view: cam_a `f4b88bb5`, `dbc39720`; cam_b `e4ab1233`, `e9c91c15`, `d8844af6`, `e33b77bc`. The sim bundles carry no segmentation, so the masks come from colour thresholds on the flat render (`keep_mask`).

The comparison grid (raw | p3 | a | b | real, two episodes, both cameras) is `robot-loop_data/pitch/sim2real-variants.png`, outside the repo.

## What `look` sees

The real `look` bands on every set. "Branch" is the look on `explore/imagegen-sim2real`. "#280" is main after apilley1's khaki fix (#280, the `fix/khaki-vision` bands from #272). Sim sets are scored against the sim's truth with `perception.match` at 40 mm. Real frames are scored against hand counts of visible tops. The fallback rows come from the `measure.py` runs in the geometry section, on the same frames.

| Set | Sheet found | Khaki, branch | Khaki, #280 | Yellow, branch | Yellow, #280 | Extra bricks, branch / #280 |
|---|---|---|---|---|---|---|
| real | 72/72 | 51/55 (93%) | 55/55 (100%) | 72/72 | 72/72 | 0 / 2 |
| raw | 38/38 | 16/24 (67%) | 16/24 | 14/36 (39%) | 14/36 | 5 / 4 |
| p3 | 60/60 | 11/30 (37%) | 9/30 (30%) | 55/56 | 53/56 | 7 / 23 |
| a | 10/10 | 3/4 | 2/4 | 9/9 | 9/9 | 7 / 6 |
| b | 10/10 | 3/4 | 4/4 | 8/9 | 8/9 | 1 / 1 |
| b0 | 80/80 | 33/39 (85%) | 35/39 (90%) | 74/76 (97%) | 74/76 | 1 / 2 |

The #280 bands find every real khaki (55/55, up from 51/55) but not p3's khaki. p3 paints khaki darker and greyer than the real bricks (median HSV 10, 68, 111 against the real 13, 77, 127), and the wider bands mostly add false bricks there (23 extra). With b0's recoloured bricks, #280 finds 2 more khaki for 1 more false brick.

## Colour statistics

Earth mover's distance to the real frames' HSV histograms, in bins (H in 36 bins, S and V in 32), and the mean histogram intersection over H, S and V (1 is identical). Regions come from each frame's own markers: the sheet's white paper, the coloured pixels on and near the sheet (bricks), and everything else (background). A second set of real frames scores 0.02 to 0.4 and an intersection of 0.95 to 0.98, which is the noise floor. Sheet hue is noise on near-white pixels, so read S, V and the intersection there.

| Set | Sheet S / V / ∩ | Bricks H / S / V / ∩ | Background H / S / V / ∩ | Khaki median HSV | Khaki in main band | Khaki in #280 bands |
|---|---|---|---|---|---|---|
| real (2nd set) | 0.02 / 0.06 / 0.98 | 0.24 / 0.28 / 0.25 / 0.95 | 0.40 / 0.07 / 0.20 / 0.98 | 13, 78, 121 | 0.75 | 0.80 |
| raw | 0.66 / 1.59 / 0.41 | 1.93 / 0.98 / 3.88 / 0.67 | 6.06 / 9.28 / 15.19 / 0.23 | 17, 79, 153 | 0.81 | 0.81 |
| p3 | 2.51 / 1.65 / 0.24 | 1.63 / 2.39 / 2.62 / 0.63 | 6.93 / 2.13 / 1.04 / 0.71 | 10, 68, 111 | 0.50 | 0.78 |
| a | 0.20 / 0.91 / 0.68 | 1.47 / 3.77 / 0.96 / 0.69 | 7.98 / 5.06 / 1.48 / 0.62 | 11, 70, 131 | 0.72 | 0.86 |
| b | 0.13 / 0.71 / 0.77 | 0.93 / 1.25 / 1.01 / 0.79 | 1.83 / 0.96 / 0.38 / 0.90 | 13, 79, 131 | 0.81 | 0.85 |
| b0 | 0.22 / 1.48 / 0.63 | 1.02 / 1.06 / 0.73 / 0.80 | 1.91 / 0.51 / 0.41 / 0.91 | 14, 76, 125 | 0.85 | 0.89 |

"Khaki" is the greyer k-means cluster of the brick pixels, the same rule for every set. Real khaki in this split is median HSV (13, 77, 127). Only 75 to 80% of its pixels fall inside the main band, which agrees with #269: the band has almost no margin. The background of b and b0 is a real photo, so it is closest to real. The model-painted background of a, and p3's, are not. b0's sheet is the furthest of the fallbacks, because the render's sheet is evenly lit and the real one is not.

## Blind test

`gpt-6.2-sol` (the newest model the key lists) saw 40 shuffled pairs of one translated and one real frame and was asked which is the real photo. The real frames were 24 R2 pairs used for nothing else. Wilson 95% intervals:

| Fake set | Right | Accuracy | 95% interval |
|---|---|---|---|
| real vs other real (control) | 18/40 | 45% | 31 to 60% |
| raw | 20/20 | 100% | 84 to 100% |
| p3 | 38/40 | 95% | 83 to 99% |
| a | 40/40 | 100% | 91 to 100% |
| b | 40/40 | 100% | 91 to 100% |
| b0 | 40/40 | 100% | 91 to 100% |

The control is at chance, so the test is fair. None of the variants fools the model. p3 comes closest, and the fallbacks are told apart every time: their sheet, bricks and arm are still the render's flat CG with hard edges, and the sim arm is a yellow block.

## Geometry of the fallbacks

A's `measure.py` from `explore/imagegen-sim2real`, unchanged, with each look. "Truth error" is the real look on the translated frame against the sim's truth. The sim look on the raw render scores 1.6 mm (5 episodes) and 1.7 mm (40). "Shift" is the move between the sim look on the render and the real look on the translation. A's p3 row is its own run on 6 episodes.

| Variant | Look | Found | Khaki | Extra | Truth error median / p90 mm | Shift median / p90 mm | Marker corner px median / max | Invented markers |
|---|---|---|---|---|---|---|---|---|
| p3 (A) | branch | 12/15 | 1/4 | 0 | 1.6 / 5.1 | 1.4 / 2.2 | 1.54 / 2.9 | 0 |
| a | branch | 12/13 | 3/4 | 7 | 2.1 / 4.5 | 1.9 / 2.7 | 0.35 / 0.5 | 0 |
| a | #280 | 11/13 | 2/4 | 6 | 2.2 / 5.3 | 2.0 / 4.2 | 0.35 / 0.5 | 0 |
| b | branch | 11/13 | 3/4 | 1 | 2.1 / 4.0 | 1.8 / 3.4 | 0.34 / 0.6 | 0 |
| b | #280 | 12/13 | 4/4 | 1 | 2.3 / 3.7 | 2.0 / 3.2 | 0.34 / 0.6 | 0 |
| b0 | branch | 107/115 | 33/39 | 1 | 3.1 / 5.8 | 1.5 / 4.2 | 0.0 / 0.5 | 0 |
| b0 | #280 | 109/115 | 35/39 | 2 | 3.1 / 5.4 | 1.5 / 3.9 | 0.0 / 0.5 | 0 |

The markers and camera pose come through exactly, by construction (corner error at most 0.6 px against p3's 2.9). The bricks' pixels do not move either. The 1.5 to 2 mm shift and the 3 mm truth error come from the real look's colour thresholds cutting a slightly different silhouette out of the recoloured pixels than the sim look cuts out of the render. Before recolouring, b found 0 of 4 khaki and a found 1 of 4, as p3 did, because the model's own khaki is too dark and saturated. Fallback a's masked edit paints brick-coloured clutter into the surroundings, hence 6 or 7 extra bricks. b and b0, with a real background, add almost none. On the 5 shared episodes b, with its model pass, measures no better than b0 without one.

## Spend

| Item | Calls | Estimate |
|---|---|---|
| Fallback a, masked edits | 10 | US$0.36 |
| Fallback b, first run (gripper visible, discarded) | 10 | US$0.34 |
| Fallback b, arm-free backgrounds | 10 | US$0.34 |
| Blind tests, `gpt-6.2-sol` | 10 runs, about 240k input tokens | under US$2.50 at up to US$10 per million |
| Total | | under US$3.60 |

Image costs use `sim2real.cost_usd` with gpt-image-1.5's published rates. b0 costs nothing, so it scales to every sim frame.

## Recommendation

Use b0 (composite plus recolouring, no image model) as the training variant. It keeps the markers exact and every brick where the sim put it. On 40 episodes, #280's look finds 95% of the bricks (khaki 90%, yellow 97%) with 2 false ones. Its background and brick colours are the closest to real of any variant, and it costs nothing per frame. The image-model pass in b adds nothing measurable, and the masked edit in a invents bricks. Neither is worth the API time.

None of the variants looks real to a vision model, and p3 doesn't either (95%). If photorealism of the bricks themselves matters for training, as opposed to colour statistics and the background, the next step is to fix it in the render, not the image model: textured brick materials, softer edges, a realistic arm mesh and a lighting gradient on the sheet. Two smaller fixes for b0 first: drop the arm from SIM_BANDS yellow so the arm isn't recoloured as a brick, and trim the 1 to 2 px pale fringe the mask leaves around bricks.

## Reproduce

From the repo root, with `PYTHONPATH=.`, `UV_FROZEN=1` and `OPENAI_API_KEY` set for the model calls:

```bash
uv run python docs/research/imagegen-sim2real/fallback.py b OUT_B0_RAW EPISODE_PREFIX... --refs BG1 BG2 BG3 BG4 --no-model
uv run python docs/research/imagegen-sim2real/fallback.py cal OUT_B0 x --src OUT_B0_RAW --real REAL_R2_DIR
uv run python docs/research/imagegen-sim2real/measure.py OUT_B0 > m_b0.jsonl && uv run python docs/research/imagegen-sim2real/summ.py m_b0.jsonl
uv run python docs/research/imagegen-sim2real/realism.py look NAME 'DIR/*/before-{cam}.png' > look.jsonl   # in any checkout
uv run python docs/research/imagegen-sim2real/realism.py score look*.jsonl --labels docs/research/imagegen-sim2real/real_labels.json
uv run python docs/research/imagegen-sim2real/realism.py hsv real='REAL/*/cam_*.jpg' b0='OUT_B0/*/before-cam_*.png'
uv run python docs/research/imagegen-sim2real/realism.py blind b0 'OUT_B0/*/before-cam_*.png' 'REAL/*/cam_*.jpg' --n 40
```
