# Collision guard (collide/): what it does and what it cannot do

**Webcams and this model are not a safety device.** The deadman in T1 (or the cordon in AUTO), T1 speed, the
e-stop and the people at the robot are the protection. The guard only refuses moves it thinks are bad and ends a
run between moves. **Nothing can stop a move once it has started**: TOUCH2 always finishes the straight line it is
on (`link.halt()` only clears R[10]). Let go of the deadman if the arm heads for anything.

## What it does

1. **Every plan, always** (realarm validation: every dry run, real run, AUTO attempt and practice plan): each move
   is checked against a model of the cell. The model holds the camera poles A and B, the robot base, the **trolley
   handrail** (measured 5 Dec, with a clamp near X -260), the arm and tool themselves, the brick the cup is holding,
   and a rule against turning the wrist more than 90 deg in one move below 200 mm (the 13:17 near miss). A refusal
   is a validation problem, so the dry run fails and nothing is sent. The real run checks again from where the arm
   really is before you approve it.
2. **Every move in a real run** (live guard, ON by default; `--no-guard` turns it off for one run): just before
   each move is sent, the same check runs from the arm's live position. It follows the cup (holding / not) and
   remembers what the plan just put down. A refused move is not sent and the run stops with the reason in plain
   words.
3. **With cameras** (off by default; `"cameras": true` in collide/config.json): before a move it also uses what
   pole cameras A and B see on the table (the World, rebuilt every 20 s and after each pick or place, about 0.5 s a
   look, from pictures taken after the arm arrived). Before a descend it checks the wrist camera's view. During a
   move the live watch looks for a hand, a falling brick or a camera knocked or covered, and the run stops after
   that move.

Every verdict, with timings, goes to `collide_guard.jsonl` in the run's log folder.

## Switching it

- `realarm/settings.json` `collide`: `static_check` (validation check, true), `enabled` (live guard in T1, true),
  `auto_mode` (live guard in AUTO, true). This block is not part of the proof hash.
- `realarm run ... --real --deadman-start [--guard | --no-guard]`, `realarm practice ... [--guard | --no-guard]`.
- collide/config.json `guard`: clearance (15 mm), the handrail and clamp (`rails`), the tool overrides (camera
  210 mm out along the bar, bar direction -174.2 deg), the wrist-turn rule, the camera settings.

## Launchers (double-click, scripts\)

- **COLLIDE_CHECK_PLAN.bat**: checks the newest plan in runs\realarm\ and runs\brick_shuffle\ against the model.
  `NO!` lines are moves it would refuse. It also lists the closest approach to each thing. Log in
  runs\collide_check.txt.
- **COLLIDE_LOOK.bat**: takes pictures with A and B, builds the World, and saves an overlay per camera plus a top
  view in runs\collide\look_<time>\ for you to check by eye.
- **COLLIDE_WATCH.bat**: runs the live watch for 60 s and prints what it sees. Close other camera programs first.

All three are read only: they never move the robot. `python -m collide selftest` checks the guard on built-in
synthetic data.

## Known weak points (worst first)

- It cannot stop a move under way. Something seen mid-move ends the run only when that move is over.
- The model is only as good as its numbers. The arm, tool and pole sizes are estimates. The camera **mount**
  between the bar end and the camera is not modelled. The handrail's ends and supports were never seen, so it is
  extended straight across the trolley. The cart handle and compressor are not modelled at all.
- The cameras cannot see white bricks on the white sheet. They over-read near the robot base, count shadows next
  to things as occupied, and cannot see under or behind the arm. Cells nobody can see are refused below 150 mm.
- The live watch also stops for people or things moving beside the trolley, and for loose air hoses (false
  alarms).
- The handrail is high: at cup height 300 mm, with the wrist turned so the camera end faces the rail (wrist
  -15..-90) and the cup at Y 470 or more, the camera clears the rail top by only 0-4 mm (the guard refuses this).
  Park and transfer at 400 mm, or keep the wrist at 0 or more there.
