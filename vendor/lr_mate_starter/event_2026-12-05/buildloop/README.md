# buildloop (kit copy)

Build what you ask for. Type or say a prompt ("a wall three long", "a tower", "an arch", "a house"), and buildloop designs it from the bricks the cameras can see, then builds it one brick at a time.

## What it does

- Prompt (text or voice) -> a wall, tower, arch or house design that uses only the bricks the pole cameras found.
- Each brick goes through the same steps: look, plan, dry run, move, park, look, judge, learn, self-debug.
- Practice mode repeats single bricks to learn corrections; evaluate mode builds and scores without learning.
- A pretend cell (`buildloop/simworld.py`) runs the whole loop in tests, with no arm or cameras.

## Where it lives

The working copy is in Alastair's kit (`C:\hack\robot_lab`). It depends on the kit's `realcam` and `realarm` packages, so it will not run from here. This folder is a copy for the team to read; robot-loop does not import it.

- `buildloop/` the package, with `BRIEF.md`
- `tests/` the buildloop tests
- `scripts/` the kit's `BUILD_*.bat` launchers, `COLOUR_TEACH.bat` and `BUILD_GUIDE.md`
- `kit_changes/` the kit files buildloop changed: `realarm/brickplan.py` and `realcam/bricks.json`
- `REVIEW.md` an independent review of the code

## How it relates to the team's stack loop

- It does not touch the tower or the stack rate.
- `buildloop/export.py` exports its steps as robot-loop episodes. Only a full 4-brick tower in the team order is exported as task `stack`; every other step is `place`.
- The export also writes a `kit/<session>` folder in the kit's run-folder layout, which `import_kit` can read.

## Safety

- Real mode is paused until the collision guard from issue #73 is installed. buildloop refuses a real run unless `python -m collide check` passes.
- The wrist turns only at a safe height.
- Y is kept at or below 500 mm in real mode.
- Every brick is its own plan, proven by a dry run, and started in T1 with the deadman held.
- Any stopped run ends the session.

## Test results

186 passed across the buildloop test files plus the kit's brick tests. 2 known failures in `test_bricks`, both from the old height limit.

## Open items

- The wrist-camera check is not wired in yet.
- The first park of a session moves diagonally, so run `PARK_CLEAR_T1` by hand first.
- The yellow colour range has to be taught (`COLOUR_TEACH.bat`).
- Place/pick correction sign: see `REVIEW.md` (the fallback from pick to place correction may have the wrong sign).
- Grip press: the kit presses 15 mm into the brick top, the team uses 5 mm. Only one can be right for the real cup.
