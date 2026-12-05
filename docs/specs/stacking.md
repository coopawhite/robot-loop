# Stacking

The challenge task. The arm stacks four Lego-style blocks into one tower, and it learns from its own attempts to fail less. This spec fixes the words, the contract between the streams and the checks that say a stream is done.

## The problem

- There are four blocks. Two are yellow 2x4 bricks (D2, 128 x 64 x 38.4 mm), and two are khaki tall 2x4 bricks (D7, 128 x 64 x 76.8 mm). All four have the same footprint, so the cameras tell the pairs apart by colour, and the two blocks in a pair are interchangeable. `vendor/lr_mate_starter/cell_model/blocks/blocks.json` gives each block's name, colour, footprint, body height, stud size, mass, cup room, and the paths of its CAD model and USD mesh in `vendor/lr_mate_starter/event_2026-12-05/cad/parts/`. `robot_loop.adapters.block_file.load()` reads it into `BlockKind` values, keyed by name.
- The blocks start upright, each on one of the free spots. The organisers' rules, recorded in the measurements form, override this and the stack order.
- The goal is one tower at the stack spot. The default order is the two khaki tall bricks at the bottom and the two yellow bricks on top, which keeps the heavy bricks low. The tower is 230.4 mm tall. Bricks of one colour look the same to the cameras, so `placed` and `order` hold kinds such as `khaki_tall_2x4`, and a kind can appear twice. Each brick's studs sit inside the brick above.
- The arm picks with a suction cup and moves in x, y, height and an angle about the vertical. It can't turn a block over.

## Words

- **Level.** The bottom block is at level 0. A block at level n sits on n blocks.
- **Surface.** This is the height above the plate that a block's bottom rests on. At level n, it is the sum of the body heights of the n blocks below. Studs don't add height, because they go inside the block above.
- **Step.** A step is one attempt: one pick and one place. Every step is one episode.
- **Stack run.** A stack run is the steps that build one tower from scattered blocks. They share a `stack_id`. An unstack run puts the blocks back on free spots, one step at a time, and its steps are episodes too.
- **Stack rate.** This is the share of stack runs that end with all four blocks in the tower. Only steps with a `stack_id` count. It is the number the pitch shows, per policy version, on the real arm.

## The contract

These pieces live in the domain layer. Every body and every stream builds against them. The stack stream lands them first, as signatures with a working fake-arm path, before anything else is built on them.

```python
# robot_loop/domain/model.py
@dataclass(frozen=True)
class Target:
    x: float
    y: float
    angle: float = 0.0
    surface: float = 0.0  # mm above the plate that the block's bottom rests on

# Correction gains press (mm). Episode gains task ("place", the default, "stack" or "unstack"), level (int), stack_id (str)
# and place (the place correction used for the block's kind and level).

# robot_loop/domain/stack.py
ORDER = ("khaki_tall_2x4", "khaki_tall_2x4", "yellow_2x4", "yellow_2x4")

@dataclass(frozen=True)
class Step:
    block: Block   # the block to pick, as the cameras see it
    target: Target
    level: int

@dataclass(frozen=True)
class Tower:
    order: tuple[str, ...]
    spot: Target
    free: tuple[Target, ...]
    kinds: dict[str, BlockKind]   # blocks.json, keyed by name

def next_step(seen: list[Block], placed: tuple[str, ...], order: tuple[str, ...],
              spot: Target, kinds: dict[str, BlockKind]) -> Step | None:
    """The next block to put on the stack, or None when every block is placed, the next one isn't seen or the tower isn't as placed."""

def next_unstack(seen: list[Block], placed: tuple[str, ...], spot: Target,
                 free: tuple[Target, ...]) -> Step | None:
    """The top block of the stack and a free spot for it, or None when no block is stacked or none can move."""

def stack_rate(episodes: list[Episode], levels: int) -> float:
    """The share of stack runs whose top level was placed."""
```

- A block's kind is its name in `blocks.json` without the trailing number, so `khaki_tall_2x4_1` is a `khaki_tall_2x4`. `Block.kind` holds the kind.
- The run loop keeps `placed`, which lists the kinds already in the tower, because the cameras can't see the blocks under the top one. A run ends when `placed` equals `order` (stack) or is empty (unstack).
- `next_step` checks the tower first. The cameras must see one block on the stack spot, of the last kind in `placed`, with its top within 5 mm of the surface; with nothing placed, the spot must be empty. `next_unstack` only takes a block from the stack spot.
- When the tower isn't as placed, or the next step needs a block the cameras can't find, the step functions return None and the loop pauses for a reset. It never guesses. A run also pauses after three failed steps in a row. After a reset, the blocks stand scattered and `placed` is empty.
- The arm doesn't move between the look that judges a step and the next step, so the next step plans from that look, and a run's first step from the cell check's. A step with a failed move looks again before the next one.
- `robot_loop/application/stack_run.py` holds the loop. `stack_run` runs one stack or unstack run, and `run_cycles` alternates a stack run with an unstack run.
- Heights are millimetres of the cup lip above PR[21], which is the cup tip touching the sheet at WORLD z -325. The limit box, including its height, comes from the calibration file, and so do the stack spot (`stack`), the free spots (`targets`) and the park pose (`park`).
- The place height is `target.surface` plus the block's body height, less the place correction's `press`. On the plate the cup lets go at the place height. On a brick it lets go 7.8 mm higher, which holds the held brick's bottom 1 mm above the 6.8 mm studs below, so the brick falls free and its socket chamfers centre it on the studs.
- The carry height is the highest of the target's surface, the surface the held block rests on and the tops of the other blocks seen, plus the held block's body height, plus 25 mm. The plan carries the block at that height, so it depends on the level.
- A step's moves are: rise to the carry height over the block, drop to the hover height, grip, rise to the carry height, carry to the target, let go, and rise to the carry height. Each step ends and starts at its carry height, so the empty cup never crosses the tower lower than its top plus 25 mm.
- Each step ends with the empty cup at the carry height above the target, where the cameras look. From there the cup sits at least 25 mm plus a body height above the top it left, and the arm rises behind it, away from both cameras, so it hides neither the target nor any brick in front of it. A step that let go with the wrist turned more than 45 degrees then turns it back to 0, so the tool's side parts point along WORLD x and not at the cameras. The next step's first move goes straight from there to the next pick.
- When the calibration file has a `park` pose (`x`, `y` and `height`), only the step that finishes a run, the last brick of a stack run or of an unstack run, and any reseat of it, ends with the empty cup at that pose. A reseat ends like any other step: above the target, with a far-turned wrist back at 0. The park move never goes lower than the step's last move.
- After letting a block go on a brick, or on the plate when the policy's `seat_mm` is above 0, the empty cup pushes it down to `seat_mm` below the place height. With `seat_mm` at 0 the push reaches the seated top.
- A 2x4 brick looks the same turned 180 degrees, so the plan turns every pick and place angle into -90 to 90 degrees, the wrist's range, after adding the corrections.
- `Block.angle` and `Target.angle` are the angle of the brick's long side in robot WORLD, counter-clockwise from +x. The plan sends them to R[15], which TOUCH adds to PR[21]'s R, so the arm's angle 0 is PR[21]'s cup turn, not WORLD 0. The cup is round, so only the turn between pick and place reaches the brick, and that turn, `ta - a`, is the same in both frames. The held brick's long side ends at the target's angle, give or take 180 degrees.
- The judge calls a step `placed` when a block of that kind is within 10 mm of the target and its top is within 5 mm of `surface` plus its body height. A step whose block sits more than 5 mm too high, such as one resting on its studs, is `not_seated`. When the block of that kind at the target sits more than 5 mm too low, or none is there, the step is `not_lifted` if a block of that kind is still within 15 mm of where the picked block stood, and `dropped` otherwise.
- On the real arm the cameras report tops only at whole-brick levels, so a stack run there (`run_robot --task stack`) also calls a `placed` step onto a brick `not_seated`, with cause `place_offset`, when the cup let go more than 6 mm (`ON_STUDS_MM`) from where the cameras saw the brick under it before the step. A brick let go that far off can't find the holes for the studs and rests on them.
- A stack run on the real arm then reseats a `not_seated` step onto a brick once (`RESEATS` in `robot_run.py`); other runs don't reseat. The reseat is a new attempt of the same level and `stack_id`, with no pick correction and the note `reseat of <id>`. Its moves are: rise to the carry height over where the cup let go, drop to the hover height, grip at the top the brick has on its studs (seated top plus 6.8 mm, less the body's grip press), rise 10 mm (`RESEAT_LIFT_MM`) or to the let-go height if that is higher, move over the brick under it as the cameras saw it before the step, turned to its angle the short way, let go at the step's let-go height, push with the empty cup as the step does, and rise to the carry height, then park. Its place correction is that x, y and angle less the target's, with the step's press. Each reseat passes the run's check, so an attended run shows its moves and waits for `yes`.

## Perception

- `Body.look()` returns every block it can see, named from `blocks.json` by its colour. A tower comes back as one block, the top one. `look` raises `NoSheet`, declared beside the `Body` port, when a camera gives no picture or its picture doesn't show the sheet. An arm run then waits for the camera: attended, until the operator presses Enter, and unattended, for three more looks 2 s apart. If it gives up, a step whose moves had all arrived stays unjudged and unrecorded, and its moves go to the run's `interrupted.jsonl`. A step with a failed move is kept as `move_failed` with nothing seen.
- The cameras are Logitech C920s at 1920 x 1080. Their focus, white balance and exposure are fixed. Each camera has a file `calibration/cameras/<name>.json` holding its lens settings and its pose in robot WORLD. The pose is solved from the ArUco sheet by the `camera_pose` command, and `robot_loop.adapters.robot.cameras.load` reads the file.
- A block's x and y are corrected for its height with `robot_loop.domain.camera.lift`, and both cameras must see it. Its `top` is the level whose outline matches both cameras best: its own height above a surface that whole bricks make. `look` reports a brick resting on its studs at the seated level, so it can't show the judge a `not_seated` brick; the real arm's stack run judges that from where the cup let go instead.
- Yellow and khaki share a hue (H 15 to 20 under the locked white balance) and differ in saturation: yellow tops read S 135 to 165 and khaki tops S 40 to 80. The khaki sides read grey, so only a khaki brick's top shows its colour.

## Policy

- Pick corrections are keyed by block kind. Place corrections are keyed by `kind@level`, such as `yellow_2x4@3`. A missing key falls back to `default`. An unstack step sets its block down on the plate, so it uses the correction for level 0 and records its own level on the episode.
- A correction has `dx`, `dy` and `angle`. A place correction also has `press`, in millimetres. A pick correction may also have a slope, so its `dx` and `dy` change with where the block is seen (`docs/specs/policy.md`).
- Version 0 has no corrections. A version reaches the arm only when its stack rate beats the current version's on the same starting layouts.

## Sim

- The sim loads the four blocks from their CAD files. The blocks collide with each other and with the table, and the arm passes through everything.
- The sim's cameras read the same files in `calibration/cameras/`. Its stack spot and free spots come from the same calibration as the real arm.
- The sim runs the same `next_step`, the same judge and the same policy file as the real arm. Only the body differs.

## Checks

1. `next_step`, `next_unstack`, the place height and the judge have unit tests, including a block resting on its studs.
2. The fake arm builds and unstacks a tower with version 0, and the judge calls every step `placed`.
3. `look` reports each block at a measured spot to within 5 mm, with its top to within 5 mm, on the real cameras.
4. A sim batch of stack runs publishes its steps and reports the stack rate and the step success at each level.
5. The real arm builds one tower in an attended run, with the same command and policy file as the sim.
6. The stack rate per policy version on the real arm comes out of the tables with one query.
