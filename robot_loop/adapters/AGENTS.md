# robot_loop/adapters/

One module or folder per outside thing. Each adapter provides a port from `robot_loop/ports.py` and holds no domain rules.

| Adapter | Connects | Port |
|---|---|---|
| `robot/` | The real arm through `robot_client.py` (`body.py`), the webcams and camera files (`cameras.py`), the calibration file (`calibration.py`) and block vision (`vision.py`) | `Body` |
| `block_file.py` | `blocks.json`, the block facts beside the CAD models, in `vendor/lr_mate_starter/cell_model/blocks/` | none; bodies and vision call it |
| `isaac/` | The simulated arm in Isaac Sim on Antioch: `body.py` is the `Body`, `cell.py` builds the stage, `kinematics.py` solves the arm, `fast.py` runs one-step stack episodes for `rl_train` and `touch.py` holds the TOUCH program's limits and cup rule | `Scene` |
| `fake/` | Alastair's pretend controller for moves (`body.py`), a pretend table of blocks and suction (`world.py`), and pretend webcams (`camera.py`) that draw the marker sheet and bricks from the camera files, for laptop runs and tests | `Scene` |
| `r2.py` | The `robot-loop` bucket in R2 | `TelemetrySink`, and a store for `bundles.py` |
| `alloy.py` | Alloy Storage, one recording per attempt or session, beside a `metadata.json` of mission filters. Pictures reach Alloy inside the mcap. Calls time out after 10 s with at most 2 attempts, and a half-finished upload gets only its missing `episode.mcap` | `TelemetrySink` |
| `kit.py` | Alastair's kit folders on disk: run logs, capture sessions with their video, robot read-outs and #37 step folders | none; `import_kit` calls it |
| `local.py` | A folder laid out like the bucket, JSON-lines rows, policy files and saved bundles. `RowReader` reads a run's dated rows files, such as `runs/robot/2026-12-05.jsonl`, with no labels or reviews | `TelemetrySink`, `EpisodeReader`, and a store for `bundles.py` |
| `bundles.py` | Attempts and labels read back from raw bundles | `EpisodeReader` |
| `basin.py` | The Iceberg tables through Basin SQL | `EpisodeReader` |
| `antioch.py` | Running `lrmate_batch` on a session and reading its results, and downloading a batch run's archive and unpacking its bundles and rows | none; `sync_sim` and `triage` call it |
| `openai_llm.py` | OpenAI's Responses API: picks the newest GPT model the key lists and asks it for JSON that follows a schema. Reads `OPENAI_API_KEY` | none; `triage` calls it |
| `github.py` | git and `gh`: a draft pull request from files on a fresh branch off `origin/main`, made in a throwaway worktree, and issue comments | none; `triage` calls it |
| `chart.py` | The pitch chart as a PNG: the stack rate per version for each source, and step success per level | none; `report --chart` calls it |
| `net_policy.py` | The network policy in PyTorch, its training step, and loading `policies/v<N>.pt` | none; `local.load_policy` and `sim/rl.py` call it |

## Vision

`robot/vision.py` turns one frame from each camera into the bricks in the work area, and `RobotBody.look` calls it.

- It returns one `Block` per brick it sees: the kind and colour from `blocks.json`, x and y in robot WORLD millimetres, the angle of the long side counter-clockwise from WORLD +x, and the top. A tower comes back as its top brick.
- The top is a level, not a free measurement. It is the kind's height above a surface that whole bricks make, such as 38.4, 76.8, 153.6, 192.0 or 230.4. A brick resting on its studs comes back at the seated level, so the real arm's stack run tells one from where the cup let go (`docs/specs/stacking.md`).
- Two bricks of one colour side by side make a 128 mm square that can be split either way. When the colour doesn't show which way, `look` leaves both out and prints a warning, so the loop pauses for a reset.
- It needs a full-size frame from both cameras. A missing frame, or one of another size than the camera file's, makes `look` raise `NoSheet` naming the camera.
- It lays each frame on the plate through the camera file's lens and pose alone (`pixels_to_plate`), at the calibration's `plate_z`, so no marker sheet need be on the table. On the saved shots this lands within 1 to 2 mm of a marker fit to the same frame.
- When a frame shows two or more sheet markers, `look` checks the camera file against them and prints a warning naming the camera and `camera_pose` when their corners land more than 5 mm (`POSE_CHECK_MM`) from where the calibration holds them. Without markers in view a moved camera goes unnoticed, and its bricks come back off by about as far as it moved.
- It reports bricks whose centre lies in the calibration's `work_area`, or up to 50 mm (`SEEN_MARGIN_MM`) outside it, so the cell check can name them; the grid it searches reaches 350 mm past the work area, where a tall tower's top lands.
- It finds bricks by colour. `BANDS` in `vision.py` holds the khaki and yellow bands, measured on the real bricks. A kind whose colour has no band, or two kinds of one colour, make `make_vision` raise.
- `robot/body.py` locks every webcam at focus 0, and each named camera at its own white balance and exposure from `COLOUR_LOCK` with gain 0, with DirectShow on Windows. The bands hold only at these settings, so pictures for tests are taken with them too.
- `Camera` asks each webcam for MJPG at 1920x1080 and 30 fps, warns when the driver grants less, and reports the granted fps in each camera's calibration in the bundle and in `look`'s output.
- `Camera` reads each webcam on its own thread and returns only a frame taken after the time asked for. On Windows, OpenCV's DirectShow `grab` waits for nothing and its first `retrieve` returns the frame held since the previous one, which can be minutes old, so the thread always keeps the second of two retrieves. `RobotBody` reads every camera at once, and `look` asks for frames from 0.25 s after the last move. Until the arm moves again, `snapshot` saves the frames the last look judged instead of reading the cameras again. After every move the body asks each camera for a frame from 0.25 s after arrival without waiting, encodes it on its own thread, and `images()` returns those of the moves between the last two snapshots as `move<NN>-<camera>.jpg`.
- `tests/test_vision.py` tests it on synthetic pictures from `fake/camera.py` and on the real shots in `tests/fixtures/arm/`, also with their markers painted out. Those shots have their bricks on the sheet, so the tests use the sheet's height as the plate; `tower_off_sheet` has a tower on the bare plate near the robot base. Run them with `uv run pytest -q tests/test_vision.py`.

## Seeing in the pretend loop

`fake/camera.py`'s `make_eyes` draws both cameras' pictures of the pretend table and runs `make_vision` on them, so `World.seen` reports what the real vision finds rather than the true blocks plus a made-up bias. The pictures can come from cameras moved `moved_mm` off their files, with sensor noise and a brightness change, while vision still uses the files. A world without eyes keeps its bias and noise model.

- Positions come back within about 1 mm with the cameras where their files say. With them moved, positions are off by about as far as they moved, and `look` warns, because the drawn pictures show the sheet markers.
- Khaki is the weak colour, and the nearest of the bare plate's pixels sit only 2 to 5 levels outside its band in the saved shots. With sensor noise of 6 grey levels, vision misses every khaki brick in the drawn pictures, while yellow holds; 5% less light with noise of 3 still finds them all.

## Rules

- Import `robot_loop.domain`, `robot_loop.ports`, other adapters and the outside library. Never import `robot_loop.application` or `robot_loop.cmd`.
- If an adapter starts deciding things about blocks, moves or labels, move that logic into `robot_loop/domain/` with a test.
- `robot/` is the only code that may address `192.168.1.10`. Against the real arm only Alastair runs it, or his own Claude at the arm laptop when he asks it to, in T1 with him at the pendant holding the deadman and the e-stop in reach.
- A sink that is not R2 is best-effort: `Fanout` logs its failure and never raises it, and `run_robot` hands Alloy's uploads to `Later`, which runs them off the attempt loop and which `run_robot` closes before the cameras. `run_robot` also puts its R2 uploads behind the run with `Behind`, which keeps a bundle locally when R2 fails and finishes its queue before `Later` closes.
- A new adapter or port adds its row here and, if it has a command, to the root's "Running the loops".
- Test adapters against their stand-ins: `fake_robot.py` on a free port, recorded images, or a temporary folder. Tests never reach R2, Basin or Antioch.

## Network policies

A network policy lives in `policies/` as `v<N>.pt` beside a `v<N>.json` that names it under `network`. `local.load_policy(path)` returns a `NetPolicy` for such a file, which answers `correction(block)` and `place(kind, level)` like `Policy`. `local.latest_policy` gives only table policies, so the table learner never loads a network, and `local.latest_network` gives the newest network policy, and `cmd/train` numbers each new table policy past every version in the folder. To run a network on any body, pass its JSON path to `load_policy`.
