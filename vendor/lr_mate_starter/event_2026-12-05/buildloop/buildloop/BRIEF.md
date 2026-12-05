# buildloop: the robot builds what you ask for (shared brief for every agent)

Alastair's request (5 Dec 2026, hackathon day, 12:42): an independent run loop in which the FANUC LR Mate
trains, debugs and evaluates itself using the cameras (two pole cameras A and B, plus the wrist camera): it
works out placement, identifies colour, finds the right place to grip, finds the baseplate grid if one is used,
and takes a text or voice prompt such as "build a wall 4 bricks long", "build a tower 4 bricks high", "add an
arch", "build a house", like a robot building a house would.

The kit lives at `/home/claude/kit` (a copy of `C:\hack\robot_lab` on the Dell, newest files overlaid at 12:50).
`buildloop/` is the new package. Read `buildloop/types.py` first: it is the contract between agents. Do not
change a type's existing fields; add optional fields with defaults if you must, and say so in your report.

## What already exists (use it, don't rewrite it)

- `realcam/find.py` `find_bricks(frames, cams, cfg, s2r, ...)`: bricks from the two pole cameras (kind D2/D7/
  D7_end, colour, robot x y yaw, top height above PR[21], conf, cams, disagree). `realcam/bricks.json`: kinds
  (L W H, studs, sockets, sym_deg), colour HSV ranges (`tan`, `white`), pitch 32, course 38.4, self-align 4.75.
- `realcam/synth.py`: synthetic camera pictures of bricks (used by `tests/test_bricks.py`).
- `realcam/servo.py`, `realcam/toolcal.py`, `realcam/wrist_auto.json`: the pole-camera hover correction using
  tool markers 48/49, and the learnt wrist-camera model.
- `realarm/brickplan.py`: `World.from_find`, `plan_move`, `plan_rotate`, `plan_stack`, `plan_tower`,
  `plan_build(spec)`, `stud_check`, `choose_wrist`; writes ordinary realarm plan files, already validated.
- `realarm/core.py`: `dryrun(plan_path)` on the pretend controller, `real_run(plan_path, host, deadman_start=...)`.
- `tools/run_bricks.py`: the find -> plan -> dry run -> real run pattern for one plan, as a subprocess chain.
- `agent/speech.py`, `agent/mic.py` (+ `docs/VOICE.md`): existing offline speech code.
- `lab/precheck.py`: reach pre-check. `config/hackathon_cell.json`: limits (TOUCH2 box X -510..160,
  Y 150..745, R[13] 0..500 since 12:06 today).

## Facts about the cell (5 Dec)

- Bricks on the day: two yellow 2x4 (D2, 128 x 64 x 38.4) and two khaki tall 2x4 (D7, 128 x 64 x 76.8). The
  kit's colour table only has `tan` (H13-23, which caught khaki on camera A) and `white`. Yellow is NOT in the
  table yet. Stud pitch 32 mm, studs 19.2 mm diameter, 6.8 mm tall, tapered: bricks self-align from about
  4-5 mm off. The cup lip is 42 mm; the cup lands on the flat middle of the top between studs.
- Other printed parts may exist: D1 2x3, D3 round arch 2x6, D4 cap 2x2, D5 baseplate 6x4, E1-E3 robot figure
  (CAD in `/home/claude/robot-loop/vendor/lr_mate_starter/event_2026-12-05/cad/`).
- Heights are mm above PR[21] (cup tip on the sheet). Tool 1 is the flange; real Z = kit Z + 250.283.
- Pole cameras are about 790 mm above the sheet, 61 degrees down. They are inside the new TOUCH2 box (issue #40):
  plans must not carry anything near them. Park the cup clear of the cameras before every look.
- Real placement error before camera correction: 8-12 mm (bigger than the studs can catch). The correction
  (`--servo`) is built but not yet proven on the real arm.

## Safety rules (every agent, no exceptions)

1. Never talk to the real controller (192.168.1.10) and never start a real run. Tests use the pretend
   controller (`realarm/pretend.py`, `tools/fake_controller.py`) and synthetic worlds only.
2. The only path to real motion is the existing one: plan file -> `realarm dryrun` PASSED -> subprocess
   `python -m realarm run PLAN --real --deadman-start --vacuum none [--servo]`, which Alastair starts by
   starting the loop in T1 and holding the deadman. Do not add AUTO, do not weaken or bypass any gate in
   `realarm/gates.py`, `realarm/core.py` or TOUCH2, and do not add a path around the dry run.
3. Do not edit files another agent owns (list below). If you need a change there, write it in your report.
4. Australian English in user-facing text. Plain words: Alastair is not a software engineer.

## Who owns what

| Agent | Owns (create/edit only these) |
|---|---|
| language | `buildloop/goal.py`, `buildloop/structures.py`, `buildloop/voice.py`, `tests/test_buildloop_language.py` |
| perception | `buildloop/scene.py`, `buildloop/grid.py`, `buildloop/grasp.py`, `buildloop/colour.py`, `buildloop/wristcam.py`, `tests/test_buildloop_perception.py`; may add colour entries to `realcam/bricks.json` only under a new key `colours_buildloop` |
| core | `buildloop/loop.py`, `buildloop/execute.py`, `buildloop/evaluate.py`, `buildloop/doctor.py`, `buildloop/memory.py`, `buildloop/__main__.py`, `buildloop/__init__.py`, `tests/test_buildloop_core.py`; the only agent allowed to edit `realarm/brickplan.py` (small, tested, backwards-compatible additions only) |
| sim | `buildloop/simworld.py`, `tests/test_buildloop_e2e.py` |
| github | nothing in the kit; reads `/home/claude/robot-loop`, writes `/home/claude/reports/github_*.md` |
| ops (later) | `scripts/BUILD*.bat`, `scripts/BUILD_GUIDE.md` |

`buildloop/types.py` and this brief belong to the orchestrator.

## Tests

Python here is 3.12-ish with numpy 2.5 / OpenCV 5.0; the Dell has numpy 2.2.6 / OpenCV 4.14, so use only APIs
present in both. Run tests with `cd /home/claude/kit && python3 -m pytest -q tests/test_buildloop_<area>.py`.
Make sure existing `tests/test_bricks.py` still passes if you touch anything it imports.
