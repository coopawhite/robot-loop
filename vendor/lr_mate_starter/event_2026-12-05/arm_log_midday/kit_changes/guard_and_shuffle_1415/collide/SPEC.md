# collide/: camera collision guard for the LR Mate cell (5 Dec 2026, hackathon day)

Read this whole file first. It is the contract between the agents building this in parallel.

## The situation

- FANUC LR Mate 200iC/5L on a wheeled trolley, driven from a laptop through a small pendant program, TOUCH2.
  The laptop writes registers: R[11] = X, R[12] = Y (robot base frame, mm), R[13] = height of the cup tip above the sheet (mm),
  R[14] = cup (0 off / 1 grip / 2 let go), R[15] = wrist angle (deg), then R[10] = 1. TOUCH2 does ONE straight linear move at
  100 mm/s with the tool pointing straight down, then sets R[10] = 2 (arrived) or 9 (refused: outside its box).
- TOUCH2's box from today: X -510..160, Y 150..745, R[13] 0..500. The owner (Alastair) wants to build a TALL TOWER of
  60 mm cubes and to work over the whole trolley plate, so collisions are now a real risk: the tower, loose cubes, the two
  camera poles, the cart handle, the compressor, air lines, the robot's own base, a hand.
- Tool: a 250.283 mm long suction tool. From the flange down: an aluminium bar about 150 x 26 x 12 mm across the axis at 60-72 mm
  from the flange (ends angled up; a Schmalz ejector and a C920 webcam hang under one end; ArUco markers 48 and 49 sit on top of
  the bar's two flats, about 40 mm either side of the axis), two printed legs about 23 x 22 x 70 mm at 29 mm either side of the
  axis, a round printed base about 71 mm diameter x 14 mm, then a spring plunger and a 42 mm bellows cup on the axis.
  Dimensions are from photos, good to about 10 mm: keep them in one config dict so they can be corrected.
- Cameras (all Logitech C920, 1920x1080, K is an ESTIMATE: fx = fy = 1400, centre 960/540, no distortion):
  - A and B on poles at the far corners of the sheet, about 785 mm above it, looking down about 61 degrees. Both see all 24
    ArUco markers of the A3 sheet; `realcam/poses.json` has their pose in the SHEET frame (re-solved on every look).
  - wrist: under the tool bar, looking down past the cup (rotate 180 in `realcam/cams.json`). `realcam/wrist_auto.json`
    holds what was learnt so far (pixel of a cube under the cup at hover 95 mm, and a 2x2 Jacobian px per mm).
- Sheet frame: mm on the A3 sheet, x right, y DOWN the sheet, z INTO the table (so a camera's `C_sheet_mm` z is negative).
  `realcam/calib.py` `Sheet2Robot` (file `realcam/sheet2robot.json`) converts sheet XY <-> robot XY.
- The robot cannot be stopped mid-move from the laptop today: `link.halt()` only clears R[10]. In T1 the owner holds
  the deadman. So the guard's main job is to REFUSE a move before it starts, and to end the run between moves.

## Standing rules (do not break these)

- Nothing in collide/ ever commands robot motion or writes robot registers on its own. It returns verdicts; the existing
  runner decides. No code may make a real run start. No change to the pendant program (you may DRAFT one in a doc).
- Webcams are not a safety-rated device. Say so in the docs; the deadman, T1 speed and the e-stop stay the real protection.
- Fail closed where it is cheap: no pictures, stale pictures, a camera that moved, cells nobody could see along the path
  = refuse or warn by a config policy (default: refuse for unseen cells the tool sweeps through below a safe height).
- Australian English in docs and messages. Plain words; no jargon in messages a tired person reads at the robot.
- Python 3.12, numpy 2.2.x, OpenCV 4.14 on the robot PC (numpy 2.5 / OpenCV 5.0 here): use only what works in both.
  No new dependencies. No GPU needed. Keep each look under about 0.5 s on a laptop CPU.

## Where things are (this working copy is /home/claude/kit, a partial copy of C:\hack\robot_lab)

- `lab/kinematics.py`: FK/IK. `K.Tool(z=...)`, `K.ik_pose([x, y, z_world, w, p, r], seed, tool)` -> URDF joints (deg),
  `K.fk_frames(q_urdf)`, `K.urdf_to_pendant`, `K.Unreachable`. WORLD origin: J1 axis at J2 height. Base mounting face Z -330.
- `lab/precheck.py` `TargetCheck`: the existing reach/box check. `realarm/runner.py` `run_prims`: the run loop (hooks:
  `monitor()` before every step, `on_hover(...)` after hover moves). `realarm/core.py`, `realarm/practice.py`: callers.
- `realcam/cameras.py`: `FrameReader`, `FreshCams` (fresh frames strictly after a moment; use these, do not write your own
  capture code), `cam_models(frames)` (per-camera K, dist, R, t in the sheet frame). `realcam/geometry.py`: `project`,
  `pixel_to_plane`, `cube_corners`. `realcam/find.py`: cube finder (`find_cubes`, colour masks). `realcam/servo.py`: tool
  markers 48/49 -> cup position, `WristModel`. `realcam/sheet.py`: the sheet's marker layout. `realcam/synth.py`: synthetic
  pictures. `realcam/eyes.py`: `RealEyes`.
- Real pictures to test on (pole cameras): `runs/realcam/find_20261205_105346/{A,B}_raw.jpg` + `find.json` (cubes and the
  arm in view), `find_20261205_105210`, `find_20261205_104813` (empty find), `find_20261205_021800` (night),
  `locate_20261205_104804/{A,B}_raw.jpg`. `runs/realcam/index_0.jpg` is a wrist-camera frame, `index_1/2.jpg` are A and B.
  There is no recorded joint pose for most of them: where you need the arm's pose for a real picture, estimate it or say so.
- Config: `config/hackathon_cell.json` (limits), `realarm/settings.json`. Add a `collide` block to a NEW file
  `collide/config.json` (defaults) rather than editing the big configs.
- mujoco is not installed here; `pip install --break-system-packages mujoco` if you need the pretend controller.

## Frames and types: `collide/types.py` (FROZEN, already written, do not edit; ask the orchestrator in your report)

Everything in collide/ works in **robot X, Y (mm)** and **h = mm above the sheet** (= R[13] for the cup tip).
A cup pose is `[x, y, h, angle]`. WORLD Z of the sheet is `SHEET_Z_WORLD` = -325; the flange is `TOOL_LEN` above the cup tip.
Types: `Capsule`, `Obstacle`, `HeightMap`, `World`, `Hit`, `MoveCheck`, `Event`.

## Modules and owners

Each agent owns ONLY its files and writes tests under `tests_collide/` named for its module. Do not edit files outside
your list (other agents are working in the same folder at the same time). Do not edit anything outside `collide/` and
`tests_collide/` unless your brief says so.

### 1. `collide/model.py` (agent MODEL): geometry and the swept-move check

```python
TOOL_GEOM: dict                                   # every tool dimension, one place
def joints_for(cup_pose, seed=None) -> np.ndarray | None          # pendant joints (deg) for [x, y, h, angle]; None = unreachable
def robot_capsules(joints_pendant, held: float | None = None, geom: dict | None = None) -> list[Capsule]
        # arm links 1..6 + tool pieces (bar, ejector, camera, legs, base, plunger, cup) + a held cube of `held` mm, WORLD mm
def capsules_at(cup_pose, held=None, seed=None) -> list[Capsule] | None
def static_obstacles(cam_poses_sheet: dict | None = None, s2r=None, cfg: dict | None = None) -> list[Obstacle]
        # the camera poles (from poses.json C_sheet_mm through Sheet2Robot: a pole is a cylinder from the table up to the
        # camera, plus the camera body), the trolley plate edge / the floor beyond it, the cart handle and the compressor
        # as configurable boxes (off by default with a note: not measured), the robot's own base column
def check_pose(cup_pose, world: World, held=None, clearance_mm=15.0, ignore=()) -> MoveCheck
def check_move(p_from, p_to, world: World, held=None, clearance_mm=15.0, ignore=(), step_mm=10.0,
               contact: str | None = None) -> MoveCheck
        # samples the straight cup-tip line, IK at each sample (same arm configuration throughout), capsules vs
        # obstacles + heightmap + self-collision (tool vs base/links 1-2) + the table (h < 0 beyond the press allowance).
        # `ignore`: obstacle labels that may be touched (the cube being picked; the tower top being placed on).
        # `contact`: "pick" / "place": the last few mm of a descend may touch the ignored thing with the CUP only.
def clearance_profile(p_from, p_to, world, held=None) -> list[dict]   # per-sample min clearance, for plots and logs
```
Also: a held cube hangs under the cup (60 mm default); the tall tower (a stack of N cubes) is just Obstacles from the scene.
Speed: a 600 mm move checked in under 50 ms. Tests: analytic cases (a pole in the way, a tower beside the path, descending
onto a tower top with `ignore`, the bar clipping a tall tower when the wrist angle is wrong, self-collision near the base,
unreachable -> a problem not a crash), and a random-fuzz comparison against a slow brute-force point-sampled check.

### 2. `collide/scene.py` (agent SCENE): what is on the table, from pole cameras A and B

```python
def foreground(img, model, s2r, robot_caps: list[Capsule] | None = None, known: list[Obstacle] = ()) -> dict
        # per camera: mask of "not bare sheet/table", mask of the robot (projected capsules, dilated), mask of known things
def carve(frames: dict, models: dict, s2r, robot_caps=None, cell=10.0, hmax=560.0, region=None) -> HeightMap
        # two-view space carving on an (X, Y, h) grid over the TOUCH box: a cell column is occupied up to the highest h
        # where every camera that can see that voxel sees foreground there; `seen` False where the arm hides it from both
def obstacles_from_cubes(found: list[dict], cube_mm=60.0) -> list[Obstacle]       # realcam.find output -> cubes / towers
def towers(heightmap, cubes) -> list[Obstacle]                                    # stacked cubes: count = round(h / 60)
def build_world(frames, models, s2r, robot_caps=None, found=None, static=()) -> World
def draw_world(img, model, s2r, world, check: MoveCheck | None = None) -> np.ndarray   # overlay for a human to check by eye
```
`robot_caps` is passed in (a list of `Capsule`, from MODEL's `robot_capsules`); do not import collide.model at module top
(MODEL is being written in parallel): take capsules as arguments and build fake ones in your tests.
The bare-table test must work on the real sheet: white A3 with black ArUco markers and engraving, on an aluminium plate,
under mixed light, cubes green / orange (also a tan and a white family exist: white on white cannot be seen by colour, so
use the two-view geometry and the known sheet pattern, e.g. warp each view to the sheet plane and compare the two views:
anything with height disagrees between the views, anything flat agrees). Report honestly what it can and cannot see.
Tests: synthetic scenes (render boxes into both real camera models), and run on the real picture pairs listed above and
save overlays under `runs/collide/` for the orchestrator to look at.

### 3. `collide/wrist.py` and `collide/monitor.py` (agent WATCH): the wrist camera and the live watch

```python
# wrist.py
class WristGuard:
    def __init__(self, cfg=None, wrist_auto: dict | None = None): ...
    def check_below(self, frame, expect: dict) -> dict
        # just before a descend: is what is under the cup what the plan expects?  expect = {"what": "cube"|"tower_top"|
        # "bare_sheet", "colour": "green"|..., "hover_h": mm above the target top, "held": bool, "held_colour": ...}
        # -> {"ok": bool, "reason": str, "score": float, "offset_px": [du, dv] | None}
    def looming(self, prev, frame) -> dict        # something getting close fast in the wrist view during a descend
    def learn(self, frame, expect) -> None        # keep a few reference views per situation (self-calibrating)
# monitor.py
class LiveWatch:
    def __init__(self, cams: "FreshCams-like", models_fn, s2r, cfg=None): ...
    def arm(self, p_from, p_to, caps_along: "callable(s in 0..1) -> list[Capsule]", world: World) -> None
        # take reference pictures; the robot's predicted silhouette along the move is masked out (plus a margin)
    def poll(self) -> list[Event]                 # non-blocking: new frames since last poll -> events
    def start(self) / stop(self) / tripped(self) -> Event | None      # background thread version
    def latency(self) -> dict                     # measured frame age per camera
```
Events to detect: something new entering the picture outside the robot's predicted silhouette (a hand, a cube falling off
the tower, the tower leaning), a camera covered / lost / frozen (stale frames), the sheet markers gone (camera knocked).
Use `realcam.cameras.FrameReader` / `FreshCams` and time.monotonic stamps; never trust a frame taken before `arm()`.
Capsules come in as arguments (do not import collide.model at module top). Tests with synthetic frame sequences and fake
cameras; measure the processing time per frame at 1920x1080 and at a downscaled working size (pick a default).
Also write `docs/COLLIDE_SKIP_DRAFT.md`: a DRAFT (not for the robot today) of the few TOUCH lines that would let the laptop
stop a move under way (FANUC `SKIP CONDITION R[16]<>0` with the `Skip,LBL[]` motion option), with the listing, why, and how
it would be tested. Mark it clearly as a draft that changes nothing.

### 4. Afterwards (agent GUARD, runs when 1-3 are done): `collide/guard.py`, `collide/__main__.py`, the runner hook, docs

Do not start this; listed so you know who calls you. GUARD wires `check_move` + `build_world` + `WristGuard` + `LiveWatch`
into `realarm/runner.py` (`run_prims`), adds `python -m collide look|check|watch|selftest`, logs every verdict, and writes
`docs/COLLISION.md` and a `.bat`.

## What to hand back (your final message)

1. Files you wrote (paths). 2. How to run your tests and the exact result (numbers). 3. What you checked on REAL pictures
and what you saw (be specific; say what was not checked). 4. Anything in this spec you had to bend, and why.
5. Known weak points, worst first. Keep it under 400 words. Do not claim anything works that you did not run.

## CORRECTION, 12:15 (the owner confirmed): the objects are 2x4 BRICKS, not 60 mm cubes

- Footprint 128 x 64 mm for both kinds, studs on top (about 2 mm). `yellow_2x4` is 38.4 mm tall, `khaki_tall_2x4` is 76.8 mm
  tall (2 of each; khaki is tan, and the kit's "orange" hue band catches it; FANUC yellow is near the yellow bricks' hue,
  so do not lean on colour). The tower, bottom up, is khaki, khaki, yellow, yellow = 230.4 mm.
- The cup grips the flat middle of the long top face. A held brick hangs under the cup as a 128 x 64 x H box whose long
  side follows the wrist angle (R[15]).
- `held` (MODEL): still accepts a float (a cube of that size) but also `{"size": [l, w, h]}`; default examples use bricks.
- `obstacles_from_cubes` / `towers` (SCENE): take a footprint and yaw per object; a tower is a stack of mixed 38.4 / 76.8 mm
  levels: report the measured height and the best-fitting combination, not round(h / 60).
- `WristGuard.check_below` (WATCH): `expect["what"]` may be "brick"; `expect` may carry "footprint_mm": [128, 64] and
  "colour": "yellow" | "khaki". Cubes must keep working (the real pictures show last night's 60 mm green/orange cubes).
- TOUCH2 on the robot now: X -510..160, Y 150..745, R[13] 0..500 (read back 12:06).
- Cooper's team repo is cloned at /home/claude/robot-loop (read it if useful: `docs/specs/stacking.md`, `calibration/`,
  `robot_loop/domain/`); do not edit it.

## RESTART NOTE, 12:15

The first three agents were stopped part-way. Their drafts are in collide/ (model.py, scene.py, wrist.py, monitor.py), with
no tests yet and nothing verified. If you are picking one up: read the draft, keep what is sound, fix or rewrite what is
not, fold in the brick correction, then write and RUN the tests. Report only what you ran.
