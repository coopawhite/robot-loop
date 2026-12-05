# Collision guard

Every move the real arm makes is checked against a model of the arm, its suction tool, a held brick and the cell before the controller hears of it. The model is ported from the arm laptop kit's `collide/` (`model.py`, `guard.py`, `config.json`). It came out of issue #73: at 13:17 on 5 Dec a straight move at hover height turned the wrist 155 degrees and the wrist camera nearly hit the trolley's handrail.

Webcams and this model are not a safety device. The deadman, T1 speed and the e-stop stay the real protection.

## Frames

A pose is what TOUCH2 takes: x and y in robot WORLD mm (R[11], R[12]), the height of the cup lip above the sheet (R[13], with the sheet at WORLD z -325, the cup tip on PR[21]) and the wrist angle (R[15], added to PR[21]'s R of 39.125). The kit's cup pose `[x, y, h, angle]` is the same, with WORLD z = h - 325. The controller reports the flange in tool 1, with z -74.717 at PR[21], so a position read back becomes a pose by taking PR[21]'s z and R off it.

## The model

- The arm is capsules from the base column to the flange, from the LR Mate 200iC/5L's links, with the tool straight down in the taught configuration (front, elbow up, J5 negative). J4 stays 0 and J6 is R less J1.
- `calibration/cell.json` holds the tool as capsules along the bar towards its camera end, across it and down from the flange; the direction of the bar's camera end at wrist angle 0; and the fixed obstacles as capsules in WORLD x, y and height above the sheet. A null bar direction checks the camera end at 0 and at 180 degrees and the worse counts.
- Each camera pole and camera comes from `position_mm` in `calibration/cameras/<name>.json`, so they move with the camera files: a pole straight under the camera from the sheet up, and the camera and clamp as a ball. The handrail is measured separately, with the arm kit's own camera model, and keeps that basis; `cell.json` says so.
- A held brick is rows of capsules along its long side, which follows the wrist angle. The real body cannot tell which brick it holds, so it counts the tallest kind in `blocks.json` (128 x 64 x 76.8 mm) from the arrival of a grip move to the next arrival, and from start-up until a move lets go. A grip or let-go that times out or loses the link may have switched the cup, so it leaves the brick counted.

## The check of one straight move

`robot_loop.domain.collision.check_move(cell, start, end, held)` samples the cup's straight line every 10 mm, counting a wrist turn by how far a point 120 mm out travels, and turns the wrist evenly along it. It refuses a move, in plain words, when:

1. the wrist turns more than 30 degrees with either end of the move below 200 mm;
2. any sample is out of reach, a joint comes within 5 degrees of its limit, J5 comes within 8 degrees of straight, or a joint swings more than 25 degrees between two samples;
3. any part but the base column comes within the cell file's clearance (15 mm) of an obstacle;
4. any part but the cup and the held brick comes within that clearance of the plate;
5. the wrist, tool or held brick comes within the self clearance (10 mm) of the base column, shoulder or upper arm, or the forearm of the base column.

Each part is grown by half of how far its ends move to the next sample, so nothing between samples is missed. `check_moves` checks a step's moves in turn.

## Where it runs

- `RobotBody.move` checks the limit box, then the guard, from the pose the last move arrived at, before any call to the controller. With no such pose (at start-up or after a timeout) it first reads the position page and PR[21]; those reads are the only calls before a refusal. A refused move answers `rejected` and prints why.
- A pose read from the controller is used only when PR[21] and the arm both point the tool straight down (W 180 and P 0 within 1 degree) in the taught configuration, FANUC `N U T`. A page that shows no configuration is refused, except from the pretend controller on a loopback address, whose page never shows one.
- `RobotBody.refusal(moves)` checks a whole step from where the cup is. The run loops in `robot_run.py` call it before each attempt or step, after the limit box, so a refused step skips or stops the run before the arm moves.
- The plan in `moves.py` turns the wrist only at 200 mm or higher (`docs/specs/stacking.md`). The guard still checks every move, because 200 mm is not safe everywhere.
- The simulator and the pretend arm do not run the guard.

## Checks

1. Each refusal rule has a test on a small test cell, and the clearance between samples is never more than a dense check finds (`tests/test_domain.py`).
2. The plan turns the wrist more than 30 degrees only at 200 mm or higher, across two steps (`tests/test_stack.py`).
3. The 13:17 carry never reaches a recording controller through `robot_run.run`, and fails on the code before this guard (`tests/test_robot.py`).
4. `RobotBody.move` refuses the 13:17 carry, the rise from the 13:17 hover into the handrail and a self-collision with no call to the controller.
5. With the measured cell, the 13:17 hover puts the camera under the handrail and a rise to 300 mm hits it.
6. A grip or let-go that times out or loses the link leaves a brick counted, so a later move that only a held brick would hit is refused with no write (`tests/test_robot.py`).
7. A start or PR[21] that is not straight down, is in another configuration, or shows no configuration from a real controller is refused with no write.
8. The poles stand under the camera files' centres, and the #100 review's pose, 12.99 mm from pole B, is refused.
