# The hackathon cubes on the FANUC simulator: results and the recommendation

4 December 2026. **Simulator only** (MuJoCo, `lab/hackathon.py`, `lab/hackathon_eval.py`). Nothing has run on
the real arm. Every number below is from a run made today unless marked **(est.)**.

## Recommendation

1. **Main plan: the LARGE cubes (60 red / 75 green / 90 blue mm, 2 mm rounds, flat tops 56 / 71 / 86 mm) with the
   existing 42 mm cup.** Simulator: pad, sort and the 90 → 75 → 60 tower all 24/24 with camera error; watch and
   rebuild 12/12 without camera error, 9/12 with it. Off-centre allowance on the smallest (60 mm) cube: 7 mm.
   The cameras then need about 2.3 mm (1 sigma per axis, camera + tool together) for under 1 % misses (est.).
2. **Backup for the organisers' cubes (25 red / 40 green / 55 blue mm, sharp edges): the 20 mm cup from the
   LB-LS7942 kit on the existing Schmalz ejector**, with a printed adaptor (`HACKATHON_HARDWARE.md`). It holds
   every cube with a wide margin, but the 25 mm cube leaves only 2.5 mm of off-centre allowance. Since the
   4 Dec evening pass (section 7) the kit re-looks and retries a failed seal and checks every place, which takes
   this cup from 55-82 % to **40/40 on pad, sort and tower** (sim, camera error). A 15 mm cup would still be
   the better single small cup (5 mm allowance).
3. **The large tower is 225 mm tall** and needs the cup 224 mm above the plate to release the red cube (280 mm
   with the kit's approach and retreat); the real arm's TOUCH program limit is about 150 mm (est., project
   notes; R[13] <= 150 confirmed by the 2 Dec read-back of TOUCH). The kit now refuses the 3-high large tower
   **before moving** when the TOUCH profile is on and offers the **2-high tower (red on green)**, which runs
   30/30 under the limit (sim). The organisers' cubes' 3-high tower (120 mm) fits under 150 mm as it is. Raising
   R[13] is a pendant change for Alastair to decide: `HACKATHON_HARDWARE.md`, "Raising the TOUCH height limit".
4. **The cell is in front of the robot** (4 Dec evening): TOUCH's box is X 250..850, Y -450..450 round PR[21]
   (about X 495, Y 4, ESTIMATE). The default layout is now `front_pr21` (section 7); the numbers in sections
   4 to 6 were made on the old +Y layout (`legacy_photo`), which TOUCH would refuse entirely.

## How the simulator decides a seal, and what was added

`lab/sim.py` casts 13 rays along the cup axis: the centre and 12 round a ring at **lip/2 - 2 mm**. All of them
must land on the same part, within 3 mm of the lip and within the tilt limit. The cup diameter is already a
parameter (`tool.cup_lip_diameter`), so no kit change was needed to try other cups. What the kit lacks is a
**hold force**: a seal holds any part under 4 kg (`max_hold_kg`), only subject to a random leak hazard. So
`lab/hackathon.py: HackathonSim` (a subclass; `lab/sim.py` untouched) adds:

* hold force F = pressure difference x effective area (the standard suction-cup formula), checked every 8 ms
  against m (g + a) along the cup axis, using the cup's actual acceleration from the motion model;
* a peel limit: the tipping moment m (g e + a h) about the lip against F x 0.25 x effective diameter (est.);
* sideways slip against lip friction 0.5 (est.);
* a **"lip" seal model** (default for these results): the ring is moved out to lip/2 + edge round, so the
  WHOLE lip has to sit on the flat of the face. The kit's own test is 2 mm more lenient (its ring is inside the
  lip); results with both are shown where it matters.

Assumptions (all **est.**, in `config/hackathon_cell.json` "suction"): working vacuum 50 kPa; effective
diameter 0.8 x lip; design acceleration 5 m/s2 for the hand calculation (the kit's motion model itself
accelerates at 2 m/s2); safety factor 2 (suction-cup makers ask for at least 1.5 on horizontal faces).

## 1. Off-centre allowance and holding, every cup size, the organisers' cubes

"sim" = measured by bisection with the kit's seal test (worst of 16 directions, two cube turns; it matches the
analytic lip/2 - 2 mm figure to 0.1 mm). "lip" = whole lip on the face (sharp edges). Negative = never seals.
Margins = hold force / load (static: m g; dynamic: m (g + 5 m/s2)); peel = peel capacity / (m x 5 m/s2 x half
the cube height).

| cup | cube | allowance sim | allowance lip | hold N | static | dynamic | meets SF 2 | peel |
|---|---|---|---|---|---|---|---|---|
| 10 | 25 | 9.5 | 7.5 | 2.5 | 27 | 18 | yes | 8.6 |
| 10 | 40 | 17.0 | 15.0 | 2.5 | 6.7 | 4.4 | yes | 1.3 |
| 10 | 55 | 24.5 | 22.5 | 2.5 | 2.6 | 1.7 | **no** | **0.37** |
| 15 | 25 | 7.0 | 5.0 | 5.7 | 61 | 41 | yes | 29 |
| 15 | 40 | 14.5 | 12.5 | 5.7 | 15 | 9.9 | yes | 4.4 |
| 15 | 55 | 22.0 | 20.0 | 5.7 | 5.8 | 3.8 | yes | 1.2 |
| 20 | 25 | 4.5 | **2.5** | 10.1 | 109 | 72 | yes | 68 |
| 20 | 40 | 12.0 | 10.0 | 10.1 | 27 | 18 | yes | 10.5 |
| 20 | 55 | 19.5 | 17.5 | 10.1 | 10.3 | 6.8 | yes | 2.9 |
| 25 | 25 | 2.0 | 0.0 | 15.7 | 170 | 113 | yes | 134 |
| 30 | 25 | -1 | -2.5 | 22.6 | | | | |
| 35 | 40 | 4.5 | 2.5 | 30.8 | 82 | 54 | yes | 56 |
| 42 | 25 | -1 | -8.5 | 44.3 | | | | |
| 42 | 40 | 1.0 | -1.0 | 44.3 | | | | |
| 42 | 55 | 8.5 | 6.5 | 44.3 | 45 | 30 | yes | 27 |

(Full table for every pair: `python3 -m lab.hackathon_eval --sweep`.)

**Pad task per cup size** (organisers' cubes, colour = trial mod 3, source jitter +-12 mm, 24 trials, lip model):

| cup | perfect eyes | with camera error | where it fails |
|---|---|---|---|
| 10 | 24/24 | 21/24 (88 %) | blue 5/8: peels off when picked off centre |
| 15 | 24/24 | **23/24 (96 %)** | red 7/8 |
| 20 | 24/24 | 19/24 (79 %) | red 3/8 (no seal) |
| 25 | 24/24 | 16/24 (67 %) | red 0/8 |
| 30, 35 | 16/24 | 16/24, 14/24 | red never seals |
| 42 | 8/24 | 8/24 (33 %) | only blue |
| 20, kit seal test | 24/24 | 23/24 | red 7/8 |
| 15, kit seal test | 24/24 | 24/24 | |

## 2. The 20 mm kit cup (LB-LS7942) on two vacuum sources (est.)

| | hobby pump (stated better than -47 kPa max; 35 kPa assumed working) | Schmalz ejector (60 kPa assumed working) |
|---|---|---|
| hold force | 7.0 N | 12.1 N |
| red 9.4 g: static / at 5 m/s2 / peel | 76x / 51x / 48x | 131x / 87x / 82x |
| green 38.4 g | 19x / 12x / 7.3x | 32x / 21x / 12.6x |
| blue 99.8 g | 7.2x / 4.8x / 2.1x | 12.3x / 8.2x / 3.5x |

Off-centre allowance on the 25 mm cube: 2.5 mm (lip) / 4.5 mm (kit test). The 18 mm spring rod helps with
**height** error (the skills press 6 mm past the believed top; 18 mm of travel absorbs about +-10 mm, est.), not
with off-centre error. Use the ejector, not the hobby pump: stronger, and no new wiring to the robot I/O.

## 3. The large set (and the earlier candidates) with the 42 mm cup

| set | cube | mass (target) | allowance sim | allowance lip | dynamic margin | peel margin |
|---|---|---|---|---|---|---|
| **large** | 60 red | 60 g | 11.0 | **7.0** | 50 | 41 |
| **large** | 75 green | 100 g | 18.5 | 14.5 | 30 | 20 |
| **large** | 90 blue | 160 g | 26.0 | 22.0 | 19 | 10 |
| x2 (candidate) | 50 | 47 g | 6.0 | 3.5 | 63 | 63 |
| x2.2 (candidate) | 55 | 58 g | 8.5 | 6.0 | 52 | 47 |
| x2.4 (candidate) | 60 | 70 g | 11.0 | 8.5 | 43 | 36 |

(The candidates assumed 3 mm acrylic shells with a 0.5 mm edge allowance; the owner chose LARGE.) Masses are not
scaled by volume: the organisers' ~600 kg/m3 would make the large cubes about 130 / 250 / 440 g; 60 / 100 / 160 g
is our recommendation (hollow print, `HACKATHON_HARDWARE.md`).

Fit (simulator layout, `config/hackathon_cell.json`): work area 600 x 500 mm at x -500..100, y 190..690 WORLD
(overhangs the plate's -X edge by 50 mm: needs the board); the large set's sort zones are 140 mm squares at
x -420 / -200 / 20, y 615; pad 115 mm (the 70 mm pad scaled by 90/55). Reach: all 572 test points reachable with a
140 mm tool; with a 245 mm tool only the far corner (-500, 690) is out of reach at 240 mm and higher above the
plate (no cube or zone goes there).

## 4. Success rates (source jitter +-12 mm, 24 trials, 12 for watch; 95 % Wilson intervals)

Camera error = `planner/rehearse.py`'s model: 2 mm per part (1 sigma, drawn again whenever a part moves),
1 mm tool offset per trial, 3 degrees.

| cubes, cup | task | perfect eyes | camera error | failures with camera error |
|---|---|---|---|---|
| **large, 42 mm** | pad | 24/24 (86-100) | **24/24 (86-100)** | |
| | sort | 24/24 | **24/24** | |
| | tower 90 → 75 → 60 | 24/24 | **24/24** | |
| | watch and rebuild | 12/12 (76-100) | 9/12 (47-91) | 3 rebuilt 13 mm off (score tolerance 10 mm) |
| | tower, 150 mm height limit | | 0/8 (0-32) | blocked placing green (needs 200 mm) |
| | tower, no limit | | 8/8; highest cup target 280 mm | |
| | pad, 150 mm height limit | | 8/8 | (held cube passes 60 mm over the table) |
| **original, 20 mm** | pad | 24/24 | 19/24 (60-91) | 5 x red not lifted |
| | sort | 24/24 | 14/24 (39-76) | 10 x red not lifted |
| | tower 55 → 40 → 25 | 24/24 | 13/24 (35-72) | 11 x red not lifted |
| | watch and rebuild | 12/12 | 11/12 (65-98) | 1 rebuilt 6.6 mm off |
| original, 15 mm | pad / sort / tower | 24/24 each | 23/24, 23/24, not run | 1 x red each |
| original, 42 mm | pad / sort / tower / watch | 8/24, 0/24, 0/24, 0/12 | same | red and green never seal |

Not run because of the environment restart: the 15 mm cup's tower with camera error and its watch test;
blind (no camera) replay with jitter on full batches (a 6-trial check gave 5/6 on the large set).

## 5. The learning loop: "robots that learn from their own runs and fail less"

`python3 -m lab.hackathon_eval --learn ...`: run a batch, group the failures by cause from the run results, pick
the simplest fix for the top cause, re-run the SAME seeds, and compare with an exact paired (McNemar) test.
The fix rules: no seal / missed + a systematic pick error (t-test p < 0.01, over 0.5 mm) → learn a grasp-offset
correction from the measured pick errors; no seal without a systematic error → re-look (two looks averaged)
and retry a failed seal 3 mm to each side; dropped in transfer → carry slower.

| run | before | fix chosen | after (same seeds) | paired | verdict |
|---|---|---|---|---|---|
| **sort, original cubes, 20 mm cup, camera error, 24 seeds** | 11/24 (46 %) | errors not systematic (mean +0.0, -0.5 mm): re-look + 3 mm retry | **22/24 (92 %)** | 11 fixed, 0 broken, **p = 0.001** | **BETTER** |
| pad, original, 20 mm, 30 seeds | 26/30 | re-look + retry | 29/30 | 3 fixed, 0 broken, p = 0.25 | not shown (too few failures) |
| pad, large, 42 mm, injected unknown cup offset (+5, -4) mm, 30 seeds | 26/30 | learnt correction (+5.6, -4.2) mm (t-test p < 1e-10) | 29/30 | 3 fixed, 0 broken, p = 0.25 | not shown |

Honest notes: the re-look gain is optimistic, because the simulator's camera error is fully random from look
to look; a real camera's error is partly fixed (calibration), which a second look does not remove. The
offset run injects an unknown cup offset on purpose (the kit's cup offset is a GUESS in `config/cell.json`); the
loop found it from the pick errors, but on the large cubes it only caused 4 failures in 30, so the gain is not
significant. On the real cell the pick error would be measured by a re-look after each pick (where the cube
sits on the cup relative to the tool centre).

## 6. Vision for these cubes (`lab/vision.py`, simulated top depth camera, 640 x 480, 42 degrees, about 1 m)

3 random scenes per set, 0.8 mm depth noise:

| cube | pixels across | colour right | position error, kit's blob centroid | position error, top face (measured cells) | size seen |
|---|---|---|---|---|---|
| red 25 | 15.0 | 3/3 | mean 1.1, max 1.4 mm | 0.3 mm | 25.6 mm |
| green 40 | 24.6 | 3/3 | 2.2 / 3.0 | 0.3 | 40.6 |
| blue 55 | 34.1 | 3/3 | 2.6 / 3.9 | 0.2 | 55.6 |
| red 60 | 37.4 | 3/3 | 3.4 / 4.4 | 0.2 | 60.7 |
| green 75 | 47.8 | 3/3 | 5.4 / 6.8 | 0.3 | 75.5 |
| blue 90 | 59.7 | 3/3 | 4.5 / 8.7 | 0.2 | 90.7 |

Colours are told apart every time. **The kit's blob centroid is pulled 1 to 9 mm off by tall cubes** (the
height map fills each cube's occlusion shadow with the nearest height, which extends the top face away from the
camera; footprints read 35 to 120 % too big). Using only the top-face cells a camera point actually landed in
brings it to 0.2 to 0.4 mm (simulated depth, perfect calibration). This is an integration request below.
The 4 mm pad is too flat to be found as an object (0/3 and 1/3 looks): find it by colour or a marker.

Real webcams (est.): the C920 is a 2-D camera, so position comes from a calibrated plane (ArUco), not depth.
At 1080p from 1 m it is about 0.5 to 0.6 mm per pixel over the 600 mm area (25 mm cube about 40 px). Map each
cube's centre on the plane at its own height (known from its colour), or a 90 mm cube 300 mm off axis reads
about 27 mm too far out. Diffuse light from two sides; matte filament.

## 7. Robustness pass and limits (4 Dec evening)

What changed in the code (`lab/hackathon.py`, `lab/skills.py`, new `lab/precheck.py`):

* **Re-look and retry a failed seal** (`Fixes.pick_retries`, default 2): a fresh camera estimate averaged with
  the earlier ones (sigma / sqrt(looks); the per-trial tool error stays), then try again. A **tight** cube (under
  3 mm of off-centre allowance: the 25 mm cube on the 20 mm cup) always gets 4 such goes (`_pick`, also used by
  `challenge/`); `Fixes(auto_retry=False)` is the plain run the learning loop starts from.
* **Look after every place and redo it** (`Fixes.verify`, `recover` 2): if the cube is not where it should be
  (dropped, slid off, missed the pad), put the cup down, look again, pick it from where it is and place again.
* **Plan check before moving** (`plan_task`): the cup must be able to seal on every cube (the 42 mm cup on the
  25 / 40 mm cubes is refused with "fit the 20 mm cup" instead of trying); the task's highest release must fit
  under the height limit, else a 2-high tower is offered (`--adapt` runs it); the work area must be inside the
  program's box.
* **Laptop-side pre-check of every target** (`lab/precheck.py`, `Executor(guard=...)`): reach (IK, MOTN-018),
  box, TOUCH R[13] 0..150. Nothing refused is sent.
* **Carry under a height cap**: the cup lifts straight up first, then carries at the cap; if the held cube
  would pass less than 8 mm over a standing cube, it goes round it (square footprints with their turns, a
  small visibility graph). Approach and retreat heights are clamped to the cap.
* A cube resting on **any face** counts as flat (the old "upright" only accepted the face it started on).

Results, simulator, camera error (`planner/rehearse.py`'s model: 2 mm per part, 1 mm tool, 3 degrees), jitter
+-12 mm. "Before" = the code at 5 pm (`--naive`). Old +Y layout:

| cubes, cup | task | before | **after** | re-look retries used |
|---|---|---|---|---|
| large, 42 mm | pad / sort / tower | 40/40, 40/40, 40/40 | **40/40, 40/40, 40/40** | 0 |
| large, 20 mm | pad / sort / tower | 40/40, 40/40, 40/40 | **40/40, 40/40, 40/40** | 0 |
| original, 20 mm | pad | 33/40 (82 %) | **40/40** | 12 |
| original, 20 mm | sort | 23/40 (57 %) | **40/40** | 26 |
| original, 20 mm | tower | 22/40 (55 %) | **40/40** | 26 |
| original, 42 mm | pad / sort / tower | 13/40, 0/40, 0/40 | 13/40, 0/40, 0/40, now **refused before moving** ("fit the 20 mm cup") | 0 |

Harsher camera (`--noise-scale 2`: 4 mm per part, 2 mm tool, 6 degrees), 30 seeds:

| cubes, cup | task | before | **after** |
|---|---|---|---|
| large, 42 mm | pad / sort / tower | 30/30, 25/30, 25/30 (red not lifted) | **30/30, 30/30, 30/30** |
| large, 20 mm | pad / sort / tower | 30/30 each | **30/30 each** |
| original, 20 mm | pad / sort / tower | 23/30, 5/30, 7/30 | **30/30, 28/30, 29/30** |

**Front layout (`front_pr21`, the default now) with `--profile touch --adapt`** (TOUCH's box and R[13] <= 150
from the 2 Dec read-back, PR[21] at (495, 4) ESTIMATE), 30 seeds: every target was accepted by TOUCH's box, the
highest cup target was 150 mm, no cube was knocked:

| cubes, cup | pad | sort | tower |
|---|---|---|---|
| large, 42 mm | **30/30** | **30/30** | **30/30** (2-high, red on green: the 3-high is over R[13]) |
| large, 20 mm | **30/30** | **30/30** | **30/30** (2-high) |
| original, 20 mm | **30/30** | **30/30** | **30/30** (3-high, 120 mm, fits) |
| original, 42 mm | 10/30 (blue only) | 0/30 | 0/30 (refused before moving) |

Front layout without the TOUCH limits (`--profile sim`, the simulator's own rules), 30 seeds: large 42 mm and
large 20 mm pad / sort / 3-high tower **30/30 each** (highest cup target 280 mm for the tower); original 20 mm
pad / sort / tower **30/30 each** (12 / 14 / 19 re-look retries). With `--layout legacy_photo --profile touch`
every task is refused before moving (the old area is outside TOUCH's box).

The `challenge/` runner on the LR Mate (cup 20, organisers' cubes, camera), before -> after the tight-cube
re-look: pad_place 24/32 -> **30/32** (the 2 left are blue cubes that ended on the pad but logged a seal leak
on the way down), stack_two 8/16 -> **16/16**, sort_colours and spoken_order **16/16** each after.

Honest notes: the re-look gain is optimistic because the simulator's camera error is fully random between
looks; a real camera's error is partly fixed (calibration) and a second look does not remove that part. The
tool error per trial is NOT reduced by re-looking, and the misses left at noise x2 are those. The layout and
PR[21] are estimates until PR[21] is read on Saturday (`python -m lab.hackathon set-pr21 --from POSREG.VA --write`).

## Reproduce

```
python3 tests/test_hackathon.py                                         # 25 tests, about 1 minute
python3 -m lab.hackathon_eval --plan --cube-set large --cup 42 --profile touch   # what fits, before moving
python3 -m lab.hackathon_eval --matrix --trials 40                       # section 7 (add --naive for "before")
python3 -m lab.hackathon_eval --matrix --trials 30 --profile touch --adapt
python3 -m lab.hackathon_eval --task stack --cube-set large --cup 42 --profile touch --adapt
python3 -m lab.hackathon set-pr21 --from POSREG.VA            # shows PR[21]; add --write to re-centre
python3 -m lab.hackathon_eval --task pad --trials 32 --jitter 12 --cup 20
python3 -m lab.hackathon_eval --task stack --cube-set large --cup 42 --height-limit 150
python3 -m lab.hackathon_eval --sweep
python3 -m lab.hackathon_eval --tables --trials 24
python3 -m lab.hackathon_eval --learn --task sort --trials 24 --cube-set original --cup 20
python3 -m lab.hackathon_eval --vision
```
Windows: `scripts\hackathon_check.bat`, `hackathon_small_cubes.bat`, `hackathon_learn.bat`, `hackathon_vision.bat`,
`hackathon_matrix.bat`. Old layout: add `--layout legacy_photo` where a command takes it (load_cfg(layout=...)).
