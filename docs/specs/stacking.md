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
    under: Block | None = None   # the tower's top block as the cameras see it, which the block goes onto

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
- `robot_loop/application/stack_run.py` holds the loop. `stack_run` runs one stack or unstack run, and `run_cycles` alternates a stack run with an unstack run.
- Heights are millimetres of the cup lip above PR[21], which is the cup tip touching the sheet at WORLD z -325. The limit box, including its height, comes from the calibration file, and so do the stack spot (`stack`) and the free spots (`targets`).
- The place height is `target.surface` plus the block's body height. The place correction's `press` sets how far below that the cup lets go.
- The carry height is the highest of the target's surface, the surface the held block rests on and the tops of the other blocks seen, plus the held block's body height, plus 25 mm. The plan carries the block at that height, so it depends on the level.
- A step's moves are: rise to the carry height over the block, drop to the hover height, grip, rise to the carry height, carry to the target, let go at the place height, and rise to the carry height. Each step ends and starts at its carry height, so the empty cup never crosses the tower lower than its top plus 25 mm.
- When the policy's `seat_mm` is above 0, the empty cup pushes the placed block down to `seat_mm` below its seated top after letting go.
- A 2x4 brick looks the same turned 180 degrees, so the plan turns every pick and place angle into -90 to 90 degrees, the wrist's range, after adding the corrections.
- The judge calls a step `placed` when a block of that kind is within 10 mm of the target and its top is within 5 mm of `surface` plus its body height. A step whose block sits more than 5 mm too high, such as one resting on its studs, is `not_seated`. When the block of that kind at the target sits more than 5 mm too low, or none is there, the step is `not_lifted` if a block of that kind is still within 15 mm of where the picked block stood, and `dropped` otherwise.

## Perception

- `Body.look()` returns every block it can see, named from `blocks.json` by its colour and footprint.
- The cameras are Logitech C920s at 1920 x 1080. Their focus is fixed. Each camera has a file `calibration/cameras/<name>.json` holding its lens settings and its pose in robot WORLD. The pose is solved from the ArUco sheet by the `camera_pose` command, and `robot_loop.adapters.robot.cameras.load` reads the file.
- A block's x and y are corrected for its height with `robot_loop.domain.camera.lift`. Its `top` is measured, not assumed from its name, so that the judge can tell a seated block from one resting on its studs. The top must be within 5 mm when two cameras see the block.
- Yellow blocks are found on the white sheet by colour, with the yellow hue band kept clear of the khaki bricks at H 17 to 18.

## Camera correction

The arm's pick error before correction was 8 to 12 mm on the real arm, and the tapered studs catch a brick released within about 4.75 mm of the brick under it. The camera correction loop closes that gap at two hovers of each step: the hover over the block before the grip, and the carry move over the target before the let-go.

- `Body.cup_seen()` answers where the cameras see the cup's axis, in WORLD x and y, and the tool's yaw, from pictures taken at least 0.25 s after the last move arrived; or None. The cup and its aim are measured by the same cameras with the same calibration, so most calibration error cancels in their difference.
- The aim is the block as the step's look saw it at the pick, and at the place `Step.under` when the block goes onto the tower, else the target, plus the place correction's `dx` and `dy`. At the place, the aim also takes off the block's offset in the cup that the last pick look measured, turned by the wrist's turn from the pick hover to the place hover (the angles sent as R[15], taken as WORLD yaw counter-clockwise seen from above, as the plan sends them; the real arm's R[15] direction is not yet measured, issue #36).
- `robot_loop.domain.servo.decide` turns one look into a nudge or a stop. A nudge moves the cup by the error, at most 15 mm per nudge and 20 mm in all, through the body's normal limit box. The loop stops when the error is within 1.5 mm (`done`), when the cup isn't seen (`blind`), and gives up (`give_up`) on a first error over 20 mm, an error that did not shrink, a third nudge already made, or nudges that would add up to over 20 mm. A nudge is x and y only; the tool's yaw is recorded, not corrected.
- After the loop stops, the rest of that stage's moves move by the total nudge: at the pick, the grip and the rise to the carry height; at the place, the let-go, the push and the rise. A blind or given-up loop keeps the nudges made so far and carries on open-loop.
- `attempt(..., servo=Settings())` turns the loop on; `servo=None` runs open-loop. `run_robot --servo auto` (the default) turns it on when the calibration names the tool markers with a measured cup offset and every webcam has a camera file.
- Every look is recorded in the episode's `servo` list, and every nudge is a move in `moves` marked with its stage (`docs/specs/episode-log.md`).
- The tool markers are ArUco DICT_4X4_50 ids 48 and 49, 22.5 mm, face up on the bar about 40 mm either side of the cup. The calibration file's `tool_markers` holds their size, the midpoint between them in each marker's own frame (`middle_mm`, for when only one is seen), the cup's offset from that midpoint in the bar's frame (`cup_from_middle_mm`) and the markers' height above the cup tip (`above_cup_tip_mm`). A marker's frame has x from its top-left corner toward its top-right corner; the bar's frame has x from 48 toward 49; in both, y is x turned 90 degrees clockwise seen from above. `cup_from_middle_mm` and `above_cup_tip_mm` are null until measured, and without `cup_from_middle_mm` the body never reports the cup.
- A marker seen by two cameras is triangulated. A marker seen by one camera sits on the plane `above_cup_tip_mm` over the cup tip, or, while that is unmeasured, where its own square's pose puts it, which is several millimetres worse.

## Policy

- Pick corrections are keyed by block kind. Place corrections are keyed by `kind@level`, such as `yellow_2x4@3`. A missing key falls back to `default`.
- A correction has `dx`, `dy` and `angle`. A place correction also has `press`, in millimetres.
- Version 0 has no corrections. A version reaches the arm only when its stack rate beats the current version's on the same starting layouts.

## Sim

- The sim loads the four blocks from their CAD files. The blocks collide with each other and with the table, and the arm passes through everything.
- The sim's cameras read the same files in `calibration/cameras/`. Its stack spot and free spots come from the same calibration as the real arm.
- The sim runs the same `next_step`, the same judge and the same policy file as the real arm. Only the body differs.

## Checks

1. `next_step`, `next_unstack`, the place height and the judge have unit tests, including a block resting on its studs.
2. The fake arm builds and unstacks a tower with version 0, and the judge calls every step `placed`.
3. `look` reports each block at a measured spot to within 5 mm, with its top to within 5 mm, on the real cameras.
4. On the fake arm with a camera 6 mm off, a brick put onto a brick standing on the spot rests on its studs open-loop and seats within 1.5 mm with the camera correction.
5. The cup is found within 0.5 mm from tool markers drawn through a camera model, by two cameras, by one camera at a known height, and by one marker and its offset.
4. A sim batch of stack runs publishes its steps and reports the stack rate and the step success at each level.
5. The real arm builds one tower in an attended run, with the same command and policy file as the sim.
6. The stack rate per policy version on the real arm comes out of the tables with one query.
