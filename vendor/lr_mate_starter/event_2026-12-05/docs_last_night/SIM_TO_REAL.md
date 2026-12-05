# Sim to real for this cell: the reality gap, randomisation, twin and cousins

Everything here is about the MuJoCo model of Alastair's LR Mate 200iC/5L cell. **All numbers are
simulator results** from runs made on 4 December 2026 (seeds and episode counts given with each).
Nothing in `rl/` has been run on the real arm. Learned policies on the real arm run in **shadow mode**
(computed and logged, not sent) unless the lab is started with `--allow-policy-motion`.

## 1. What the simulator models, and what it guesses

| Part of the cell | In the simulator | Source / status |
|---|---|---|
| Arm kinematics (FK, closed-form IK, J2/J3 coupling, joint limits) | exact model | tested against the arm's 1 Dec reach test (`docs/RESULTS.md`) |
| Arm motion | position controlled, follows `lab/motion.py` (8 ms interpolation, T1 250 mm/s cap, trapezoid profiles, joint speed limits) | a model, **not FANUC's planner**; real acceleration, settling and path rounding differ |
| Contacts that push the arm | none: the arm is kinematic, contacts are only detected | real arm: a crash stops it via collision detection, a soft contact can deflect a part |
| Suction | weld on when a 13-ray seal test passes (lip on one face, within 3 mm, tilt within `max_tilt_deg + 5`); leak hazard from seal quality, off-centre load and speed | a model; real vacuum level, cup wear, ejector delay and porous timber are not measured |
| The cup geometry | rigid cylinder, no collisions (the cup passes through parts; only the plunger bottoming out counts) | real bellows cup deflects and can push parts |
| Parts | rigid boxes and cylinders with nominal sizes and masses, MuJoCo friction 0.8 | real parts: as measured, timber is porous |
| Plate height | `plate.top_z = -330 mm` | **INFERRED from one photo** |
| Sheet, spawn area, fixture | positions in `config/cell.json` | **GUESS** |
| Cup offset (tool frame) | `tool.cup_offset_z = 140 mm`, no x/y offset | **GUESS** |
| Cameras (cam_a, cam_b) | poses and field of view | **GUESS** |
| Part positions the policy sees | simulator truth, plus the errors from `rl/domain_rand.py` | real: from the camera pipeline (`lab/vision.py`), error not yet measured |
| Timing | actions applied at exactly 10 Hz, no latency unless randomised | real: TLSRV round trip ~3 ms on the virtual controller; camera latency unknown |

`python3 -m rl presets` prints every entry of `config/cell.json` whose status says GUESS or INFERRED.

## 2. Which errors matter (measured on the scripted controller)

The reactive scripted controller (`rl/expert.py`, the base of the residual work, with its alignment
hysteresis) on the place task, seeds 100 to 119 (20 episodes per preset; `runs/rl/base_robustness.json`):

| Preset | Success |
|---|---|
| none | 19 / 20 (the miss is the simulator's random seal leak) |
| mild | 16 / 20 (3 drops, 1 time-out) |
| wide | 3 / 20 (13 time-outs, 4 drops) |

One factor at a time at its "wide" value, everything else nominal, seeds 200 to 207 (8 episodes each,
so these only separate "harmless" from "breaks it"):

| Factor (wide value) | Success | Failure |
|---|---|---|
| per-part camera error 4 mm (1 sigma) | 6 / 8 | drop, time-out |
| part yaw 6 deg, size 2 mm, mass 40 %, friction 0.5-1.5x | 8 / 8 each | |
| systematic camera bias up to 6 mm | 7 / 8 | drop |
| random tool offset 2 mm (1 sigma) | 7 / 8 | drop |
| vacuum strength 0.3-4 kg, leak chance up to 5 %, tilt threshold 10-15 deg, plate height +-3 mm, speed 0.7-1.3x | 8 / 8 each | |
| seal quality x0.7-1.0 | 5 / 8 | drops in transit |
| **action latency 0-2 steps (0-200 ms)** | **2 / 8** | time-outs: it oscillates over the part |
| observation jitter 2 mm per step | 7 / 8 | drop (before the hysteresis was added it was 6 / 8 with time-outs: the 2.5 mm alignment test flickered) |
| **unknown fixed tool offset (9, -6) mm** | **1 / 8** | time-outs: the seal never forms (the lip lands over the part's edge) |

So for this cell the things to measure first are **latency** and **the cup's real x/y offset**, then the
camera's per-frame jitter and the seal quality; the physical parameters (friction, mass, plate height) hardly matter for
suction pick-and-place of these parts.

## 3. Measurement checklist for the real cell

Each item says how to measure it and which randomisation factor it sets.

| # | Measure | How | Sets |
|---|---|---|---|
| 1 | Plate height at 5 points | jog the cup until the plunger just touches, read Z (T1, low override) | `plate.top_z`; spread -> `plate_z_mm` |
| 2 | Cup offset x, y, z | touch a sharp point from 4 wrist orientations (4-point TCP method on the pendant) | `tool.cup_offset_z`; residual x/y -> `tool_xy_mm` (and whether a fixed `tool_bias` exists) |
| 3 | Camera error, per part | place a 50 mm cube at 10 surveyed points (touched with the cup), compare with `lab/vision.py` | mean -> `camera_bias_mm`; spread -> `part_xy_mm` |
| 4 | Camera jitter | 100 frames of a still scene: std of each part's position | `obs_noise_mm` |
| 5 | Latency | log the time between a TLSRV target and the first encoder change, and camera frame age | `latency_steps` (round up to 0.1 s steps) |
| 6 | Speed tracking | command 100 / 250 mm/s straight moves, time them | `speed_scale` |
| 7 | Vacuum hold | hang weights on a sealed cup until it lets go; with porous timber too | `vacuum_hold_kg`, `seal_quality_scale` |
| 8 | Seal vs tilt | seal on a surface tilted 0, 5, 10, 15, 20 deg | `max_tilt_deg` |
| 9 | Drops in transit | 50 carries at 250 mm/s with each part type | `leak_prob` |
| 10 | Part sizes and masses | calipers and scales | `PartSpec.size`, `mass`; spread -> `part_size_mm`, `part_mass_frac` |
| 11 | Friction | tilt the plate (or a sample board) until a part slides: mu = tan(angle) | `friction` |
| 12 | Sheet, zones, fixture positions | touch the corners with the cup | `config/cell.json` (removes the GUESS status) |

## 4. Randomisation presets and how to set them from measurements

`rl/domain_rand.py` is the kit's one randomisation module. Factor names match `cloud/scenarios.py`;
the **mild** preset's camera, tool and part errors are imported from `planner/rehearse.py` DEFAULT_NOISE,
so a plan rehearsal and a policy evaluation at "mild" assume the same errors.

| Factor | none | mild | wide |
|---|---|---|---|
| part_xy_mm (sigma, per part, constant in an episode) | 0 | 2.0 | 4.0 |
| part_yaw_deg (sigma) | 0 | 3.0 | 6.0 |
| part_size_mm (sigma) | 0 | 1.0 | 2.0 |
| part_mass_frac (sigma) | 0 | 0.2 | 0.4 |
| tool_xy_mm (sigma, constant in an episode) | 0 | 1.0 | 2.0 |
| camera_bias_mm (uniform magnitude, random direction) | 0 | 0-2 | 0-6 |
| friction (x) | 1 | 0.8-1.2 | 0.5-1.5 |
| vacuum_hold_kg | 4 | 1-4 | 0.3-4 |
| leak_prob | 0 | 0-0.02 | 0-0.05 |
| seal_quality_scale | 1 | 0.9-1.0 | 0.7-1.0 |
| max_tilt_deg | 15 | 15 | 10-15 |
| speed_scale | 1 | 0.9-1.1 | 0.7-1.3 |
| latency_steps (0.1 s) | 0 | 0 | 0-2 |
| obs_noise_mm (per step) | 0 | 0.5 | 2.0 |
| plate_z_mm | 0 | 0 | -3 to +3 |

Rules for setting them from the checklist:

* **Measured systematic errors go into the twin, not into the randomisation.** If item 2 finds the cup
  is 9 mm off in x, fix `config/cell.json` (or the tool frame on the controller). Randomise only the
  part you cannot remove: the measurement's own uncertainty.
* **Spreads become sigmas.** Set a Gaussian factor to the measured standard deviation, and a uniform
  range to about the 5th to 95th percentile; widen by 25 to 50 % for "wide" so a policy trained there
  has margin.
* **Latency and jitter are not optional.** Latency is what breaks this controller (section 2); put the
  measured values in even for "mild".
* A custom preset is a dict: `LabEnv(rand={"latency_steps": ("int", 1, 1), "obs_noise_mm": ("fixed", 1.2)})`.

## 5. Digital twin vs digital cousins

* **Digital twin** = this cell as measured: `config/cell.json` (`domain_rand.twin()`). It has to be
  *right*: every GUESS in it is a systematic error that randomisation can only hide, not fix.
* **Domain randomisation** = the robot's beliefs differ from the truth in ways it is not told about
  (camera error, tool error, physics). The observation is built from the beliefs, the simulator holds
  the truth.
* **Digital cousins** (after Dai et al. 2024) = a family of *different scenes the robot is told about*:
  another part set, zones moved and renamed, the plate re-levelled 2 mm higher, the fixture moved.
  `domain_rand.cousin(rng)` makes one (plate within +-3 mm, zone centres shifted up to 25 mm and
  shuffled, kept on the plate, inside the motion limits and 125 mm apart; fixture moved up to 15 mm);
  `domain_rand.cousin_parts(rng, cfg)` makes a part set (cubes, blocks, slabs, pucks, cans, tall blocks).
  `LabEnv(cousins=True)` draws a cousin per episode. Training across cousins buys robustness to the
  layout changing (the classic imitation-learning failure in `docs/RESULTS.md`, where moving the home
  pose took a BC policy from 100 % to 24 %); training across randomisation buys robustness to error.

## 6. What would close the gap further

* Replace guessed geometry (checklist items 1, 2, 12) before any policy is trusted in shadow mode.
* Model latency in the lab's policy runner, not only in RL training (integration request in `docs/RL.md`).
* For contact-rich work (pushing, insertion with force), a kinematic arm is not enough; Isaac Lab via
  the kit's `cloud/` package (`cloud/backends/isaaclab.py`) is where torque-level control and
  thousands of parallel randomised scenes belong.
