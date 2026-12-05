# teamloop: the team's robot-loop port on our simulator

**Simulator only.** Nothing in `teamloop/` talks to the controller at 192.168.1.10, and it never commands
the real robot.

Cooper's `robot-loop` repo has a ports-and-adapters design. Its `core/` (loop, policy, judge, learner, log)
drives an arm through three calls. `teamloop` puts that port on our MuJoCo LR Mate, which has suction
physics and a rendered camera. It also wraps the port in our laptop-side safety checks, writes attempt
bundles in the team's shape, and runs the "learn a hidden 6 mm camera error" story from start to finish.

    python -m teamloop demo --attempts 50 --policy v0.json      (scripts\teamloop_demo.bat)
    python -m teamloop check                                    (scripts\teamloop_check.bat: 1 attempt + bundle check)
    python -m teamloop limits --vision model                    (what TOUCH / the checks refuse)
    python tests/test_teamloop.py                               (scripts\teamloop_test.bat, under 60 s)

## The port

```python
from teamloop import SimArm, CheckedArm
arm = CheckedArm(SimArm(seed=0))          # 25/40/55 mm cubes, 15 mm cup, pad task, our safety checks
blocks = arm.look()
r = arm.move(x, y, height, cup, angle)
path = arm.snapshot()
```

| call | what it does |
|---|---|
| `look()` | List of blocks the top camera sees: `{"id", "kind", "x", "y", "height", "angle", "size_mm", "t"}`. x and y are mm in TOUCH's frame (R[11], R[12]). `height` is the top face in mm above PR[21]. `angle` is the block's yaw relative to PR[21]'s R, folded into ±45°. This is a **measurement**: a MuJoCo depth render goes through `lab/vision.py`, then a per-look noise is added (1 sigma `camera_noise_mm`, default 2 mm, the kit's figure). The arm is hidden in the render because the real loop looks with the arm parked. |
| `move(x, y, height, cup, angle)` | One TOUCH move. Returns `{"ok", "r10", "alarm", "code", "reason", "pose", "vacuum", "t", "warnings", "action", "sim"}`. It never raises on a refusal. `code` is `None`, `move_rejected`, `out_of_reach` or `operator_stop`. |
| `snapshot(path=None)` | Saves a 320 x 240 PNG of the top camera (arm visible) and returns the path. |

Extras that are **not** part of the port: `reset(seed)`, `place_target()` (the pad as a fixture
position, not from the camera), `manual_cup(on)` (the operator's vacuum switch), `operator_stop()`,
`pose()`, `capabilities`, `describe()`. These are sim only: `truth()`, `pick_log()`, `seal_allowance(kind)`.

### TOUCH semantics, as emulated

* The registers are written first: R[11] = x, R[12] = y, R[13] = height, and R[14] = cup, R[15] = angle
  (the last two only with the drafted lines). Then R[10] = 1.
* TOUCH refuses with **R[10] = 9** when X is outside 250..850, Y is outside -450..450 or R[13] is outside
  0..150. These limits are re-read from `config/hackathon_cell.json` `controller_limits.touch` every
  run, so a change there is followed. A refused move does not move the arm (`code = move_rejected`).
* Otherwise the arm moves to PR[21] with X and Y replaced and Z = PR[21].Z + height, as L 100 mm/s FINE.
  PR[21].Z is taken as the plate top (`pr21_z_above_plate_mm` = 0, an ESTIMATE).
* If the target or the straight line to it cannot be reached, the move gets **MOTN-018**: `alarm =
  "MOTN-018 ..."`, `code = out_of_reach`, and R[10] stays 1 (the program has stopped). Any other motion
  alarm (for example MOTN-023) is reported the same way, with its code in `alarm`.
* The cup acts **after** the move (drafted 3 Dec, not on the robot):
  * 1 = suction on, with a 0.3 s dwell for the seal (only if it was off)
  * 2 = suction off, then a 0.3 s blow-off puff
  * 0 = **suction off with no puff** (`cup_zero="off"`, the literal reading of "off")
  
  `SimArm(cup_zero="hold")` makes 0 mean "leave the suction as it is". **Cooper: which one is it?** With
  "off", a carry move must send cup = 1 or the block drops.
* `angle` sets the tool R as PR[21].R + angle.
* `SimArm(current_touch=True)` emulates TOUCH as it is on the robot today. Cup and angle are ignored,
  with a warning the first time, and the vacuum is switched only by `manual_cup(True/False)`. The demo
  loop calls `manual_cup` after the grip and release moves when `capabilities["cup_register"]` is False.

### Frame

Since 4 Dec the configured work area is in front of the robot, centred near PR[21] (`load_cfg` default
layout). The simulator frame **is** the robot's base frame there (`TouchFrame` identity). With the old
`legacy_photo` layout, where the work area is beside the base, `TouchFrame` rotates port x/y about J1 so
the centre of the TOUCH box points at the work area. That keeps reach, wrist and clearance checks
meaningful. `SimArm(layout=...)` passes a layout name to `lab.hackathon.load_cfg`.

### Fault injection: `SimArm(faults={...})` (`--fault KEY=VALUE` on the command line)

| key | meaning |
|---|---|
| `cup_length_err_mm` | The real cup is this much longer (+) or shorter (-) than taught, so the tip lands lower or higher. The cup length is known to about 10 mm. -10 never reaches the face (seal_fail); +8 is taken up by the bellows. `"random"` picks a value in ±10. |
| `camera_offset_mm` | `[dx, dy]` added to every look (the hidden camera error; the demo default is 6, 0). |
| `camera_noise_mm` | 1 sigma per axis per look (default 2.0). |
| `knocked_camera` | `{"after_looks": n, "offset_mm": [dx, dy], "rot_deg": r}`: after n looks the camera is off by this much more. |
| `leaky_cup` | The probability that a grip loses its vacuum 0.3 to 2.5 s after sealing. |
| `drop_in_carry` | The probability that a held block falls off during a move. |
| `vacuum_scale` | Scales the hold force (a weak pump is below 1). |
| `random_leak` | The kit's own seal-quality leak hazard (lab/sim.py), on by default. |

The smallest brick (25 mm) seals on the 15 mm cup only within **5.0 mm** of its centre. The figure comes
from `lab/hackathon.py` `seal_tolerance`, lip model, sharp edges. The 40 mm brick seals within 12.5 mm and
the 55 mm brick within 20 mm. That is why a 6 mm camera error fails the red block almost every time and
the others hardly ever.

## CheckedArm(inner): our safety checks on any arm

`CheckedArm(arm)` passes `look` and `snapshot` straight through. Every `move` is checked on the laptop
first, and a refused move never reaches the inner arm:

* **TOUCH's box and height** (X, Y, R[13] as above). A failure is reported as `move_rejected`, the same
  thing TOUCH's flag 9 would give.
* **`lab/precheck.py` TargetCheck(cfg, "touch")**: reach, plus the kit's command box and height cap read
  from config.
* **The straight line from where the arm is**, checked every 10 mm with `realarm/validate.py`
  `_move_check`: reach (MOTN-018, reported as `out_of_reach`), the wrist singularity (|J5| below
  `wrist.problem_deg` = 8°, a MOTN-023 risk), J5 changing sign, a configuration flip, and the flange and
  wrist clearance above the plate.
* **The cup target** no more than `clearance.cup_below_plate_mm` below the plate top, and any low target
  (under 80 mm) over the plate.

The numbers come from `realarm/settings.json`. A refusal returns `{"ok": False, "refused_by": "laptop",
"code", "reason", "checked"}`. Use `CheckedArm(arm, strict=True)` to raise `MoveRefused` instead.
Warnings (near the singularity, near a joint limit, near the edge of reach) come back in `warnings`.
`CheckedArm` can wrap their `adapters/robot` arm as well, so a refusal happens on the laptop with a
reason instead of on the pendant.

## Bundles (team shape, local folder)

`BundleWriter(root).write(row, frames, before_png, after_png)` writes this layout:

    <root>/raw/<attempt_id>/<written_at>/
        attempt.json     robot.episodes row
        frames.jsonl     robot.frames rows (one per move, LeRobot columns)
        review.json      failures only: our rule-based cause (stand-in for their AI review)
        before.png  after.png
        manifest.json    WRITTEN LAST (temp file + rename): [{name, bytes, sha256}], rows, kind

`written_at` is ISO UTC with `-` instead of `:` so the folder name works on Windows. A correction is a new
bundle with the **same attempt_id and a later written_at** (`kind: "correction"`, `correction_of` set).
`read_bundles(root)` returns the newest bundle of each attempt, and `check_bundle(dir)` verifies one
against its manifest.

**Renaming fields:** each key is spelled once, in `teamloop/bundle.py`: `FIELDS` (attempt.json),
`FRAME_FIELDS` (frames.jsonl) and `MANIFEST_FIELDS`. Change the right-hand side of a table and nothing
else.

### attempt.json (robot.episodes)

| field | meaning |
|---|---|
| `attempt_id` | `<run_id>-<index>-<6 hex>` |
| `written_at`, `started_at` | ISO UTC |
| `run_id`, `episode_index` | the run, and 0.. within it |
| `source`, `adapter`, `weight` | sim / real, lab_sim, learning weight (real 5, sim 1) |
| `policy_version`, `policy_correction_mm`, `explore_shift_mm` | what the policy and the learner added |
| `block_id`, `block_kind`, `seen_mm` [x, y, height], `aim_mm` [x, y] | the block, where look() saw it, where the cup was sent |
| `target_id`, `target_mm` | the pad |
| `placed`, `reward` | the judge's verdict (camera, from a look after the place) and 1/0 |
| `failure_cause` | one of the fixed list, or null when placed |
| `failure_detail`, `diagnose_label`, `rule_cause` | words; challenge/diagnose.py's label; our rule's cause |
| `n_moves`, `duration_s`, `touch_mode` (drafted / current), `seed`, `note`, `correction_of` | |
| `sim` | **SIM ONLY**: true position before and after, `vision_error_mm`, `pick_error_mm` (aim minus truth), seal allowance, faults, events, `truth_placed` |

### frames.jsonl (robot.frames, LeRobot v2 column shape)

| column | meaning |
|---|---|
| `episode_id`, `episode_index`, `frame_index`, `index` | `index` runs through the whole run |
| `timestamp` | s since the attempt started (sim time) |
| `task_index`, `task` | 0, "pick the block and place it on the pad" |
| `observation.state` | [x, y, height, vacuum 0/1, angle] **before** the move |
| `action` | [x, y, height, cup code 0/1/2, angle] |
| `observation.images.top` | `before.png` on frame 0, `after.png` on the last frame, otherwise null |
| `next.reward`, `next.done` | 1.0 / true on the last frame of a placed attempt |
| `move_ok`, `touch_r10`, `alarm`, `move_code`, `phase` | the move's result; phase is approach, grip, lift, carry, release or retreat |

### Failure causes (their fixed list)

There are two sources:

* **The rule** (`teamloop/loop.py` `_sim_facts`). It uses what a re-look or a wrist camera could measure:
  * a refusal or alarm gives move_rejected, out_of_reach or operator_stop
  * not lifted, with the cup within the block's seal allowance, gives **seal_fail**
  * not lifted, with the camera off by more than the allowance, gives **vision_miss**
  * otherwise, not lifted gives **cup_offset**
  * a drop after the lift gives **drop_in_carry**
  * released but not on the pad gives **place_offset**
  * on the pad in truth but not by the camera judge gives **unknown**
* **challenge/diagnose.py** runs over the run so far, and its per-attempt label is mapped onto the list:

| diagnose label | cause |
|---|---|
| camera_noise | vision_miss |
| open_loop | vision_miss |
| tool_offset | the rule's vision_miss or cup_offset (diagnose cannot tell camera from tool), else cup_offset |
| weak_grip | seal_fail, drop_in_carry or place_offset, by where it failed |
| heavy_object | drop_in_carry |
| not_lifted | seal_fail |
| dropped_in_transfer | drop_in_carry |
| blocked_by_limit | move_rejected |
| missed | place_offset |

`failure_cause` is the rule's cause wherever the rule has direct evidence (refusal, alarm, stop, drop,
place). It is also the rule's cause when diagnose says plain not_lifted but the cup was off by more than
the allowance. diagnose's camera bound (3 sigma + 1 = 7 mm) is wider than the small brick's 5 mm, so
diagnose cannot see that case. Everywhere else `failure_cause` is diagnose's label, mapped. Both inputs
are kept in the row.

## Policy and learner

`policies/vN.json` (shipped `teamloop/policies/v0.json`; a bare `v0.json` is also looked for there):

```json
{"format": "robot-loop.policy/0", "version": 1, "kind": "per_block_offset", "frame": "touch", "units": "mm",
 "offsets": {"red": [-3.5, -2.1], "green": [-0.6, 2.2], "blue": [0.7, -0.5]}, "default": [0, 0],
 "parent": 0, "trained": {"rule": "...", "per_kind": {...}, "attempts": 30}}
```

`Policy.correction(block)` gives `(dx, dy)`, which is added to the camera's position. `from_dict` also
accepts `shift` / `offset_mm`, and per-block `{"dx", "dy"}`.

The learner (`loop.update_policy`) follows Cooper's plan. It tries small random shifts (1 sigma `--sigma`
mm per axis) around the current policy, with reward = placed. The new offset for each block kind is the
**weighted mean of the shifts that worked** (real attempts weigh 5, sim attempts 1). A kind with no
success keeps its offset.

## Demo numbers

The run was `python -m teamloop demo --attempts 50 --policy v0.json`, which takes about 11 minutes on 2
cores. Settings: hidden camera error +6 mm in x, 2 mm camera noise, kit leak hazard on, CheckedArm, red /
green / blue in turn. Each learning round used 30 exploration attempts at sigma 3 mm, and each version was
scored on 50 greedy attempts. The output is in `runs/teamloop/demo_50/` (`report.json`, `policies/`,
`raw/`).

| version | red (25 mm) | green | blue | all | 95% CI | red offset learnt (mm) | failures |
|---|---|---|---|---|---|---|---|
| v0 (no shift) | 3/17 | 17/17 | 16/16 | **36/50 = 72%** | 58-83% | (0.0, 0.0) | vision_miss 14 |
| v1 | 14/17 | 17/17 | 16/16 | **47/50 = 94%** | 84-98% | (-3.5, -2.1) | vision_miss 3 |
| v2 | 15/17 | 17/17 | 16/16 | **48/50 = 96%** | 87-99% | (-6.3, -1.7) | vision_miss 1, cup_offset 1 |
| v3 | 16/17 | 17/17 | 16/16 | **49/50 = 98%** | 90-100% | (-6.4, +0.5) | vision_miss 1 |

Exploration rounds placed 22/30, 25/30 and 28/30. The learner found the hidden error: the red offset
went to -6.4 mm in x against the injected +6 mm, and the y component wandered and came back. The green
and blue offsets drifted by up to 3.6 mm, which is harmless inside their 12.5 and 20 mm allowances (see
the learner note below). 290 bundles were written and all 290 passed `check_bundle`, about 45 MB with
the PNGs. The 35 failures were labelled vision_miss 32, drop_in_carry 2 (the kit's random seal leak) and
cup_offset 1. In the simulator's truth none of the 35 was on the pad, so the camera judge gave no false
negatives.

## Dropping it into robot-loop (notes for Cooper)

1. Copy `teamloop/dropin/adapters/lab_sim/` into robot-loop as `adapters/lab_sim/`.
2. Set `ROBOT_LAB_PATH` to a robot_lab checkout, and install its `requirements.txt` (mujoco, numpy, scipy).
3. In code: `from adapters.lab_sim import make_arm`, then `arm = make_arm(seed=0)`. This gives
   `CheckedArm(SimArm)`; `checked=False` gives the bare sim. `cup` can be 0/1/2, "off"/"grip"/"let go", or
   an Enum whose value or name is one of those.

`make_arm(seed=0)` options: `faults={...}`, `current_touch=True`, `cup_zero="hold"`,
`vision="model"` (truth + noise, no rendering, for fast CI) and `layout=`.

Open questions, where I picked something. Each choice is easy to change:

* **The return value of `look()`.** I used a list of dicts with `kind` (block colour) and `height` (top
  face above PR[21]). What does `core/` expect?
* **The return value of `move()`.** I used a dict, and the move never raises. Do they want exceptions?
  `CheckedArm(strict=True)` raises `MoveRefused`.
* **`snapshot()`.** Mine returns a PNG path. Do they want bytes or an array?
* **Cup code 0.** I took it as suction off with no puff (see above). Is it meant to be "no change"?
* **The schemas.** The plan page gives no manifest or column names for `robot.episodes`,
  `robot.frames` or `robot.reviews`. The names here are a proposal; see the rename tables.
* **The judge.** Ours looks again after the place: the block must be within the pad's ±35 mm and at pad
  + size height (±6 mm). The pad itself (4 mm) is not seen by the camera, so its position is a fixture.
* **The learner's averaging.** It is per block kind. The 40 and 55 mm blocks succeed over a wide area, so
  their averages say little; only the 25 mm brick pins the camera error down. Pooling the kinds, or
  weighting by the seal allowance, would learn faster.

## Files

`teamloop/`:

* `__init__.py`
* `__main__.py`: the demo, check and limits commands
* `touch.py`: cup codes, TouchLimits, TouchFrame, CAUSES
* `simarm.py`
* `checked.py`
* `bundle.py`
* `loop.py`: attempt, causes, batch, learner
* `policy.py`
* `png.py`
* `policies/v0.json`
* `dropin/adapters/lab_sim/__init__.py`

Also `tests/test_teamloop.py` and `scripts/teamloop_demo.bat`, `teamloop_check.bat`, `teamloop_test.bat`.
Existing code under `lab/`, `realarm/` and `challenge/` is only read, never changed.
