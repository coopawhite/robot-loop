# robot_loop/adapters/

One module or folder per outside thing. Each adapter provides a port from `robot_loop/ports.py` and holds no domain rules.

| Adapter | Connects | Port |
|---|---|---|
| `robot/` | The real arm through `robot_client.py` (`body.py`), the webcams and camera files (`cameras.py`), the calibration file (`calibration.py`, with the cup's `grip_press_mm`, `cup_hold_mm` and `push_mm`) and block vision (`vision.py`) | `Body` |
| `block_file.py` | `blocks.json`, the block facts beside the CAD models, in `vendor/lr_mate_starter/cell_model/blocks/` | none; bodies and vision call it |
| `isaac/` | The simulated arm in Isaac Sim on Antioch: `body.py` is the `Body`, and with `see()` its `look` runs the real vision on the rendered frames, `cell.py` builds the stage and draws the marker sheet, `kinematics.py` solves the arm, `fast.py` runs one-step stack episodes for `rl_train` and `touch.py` holds the TOUCH program's limits and cup rule | `Scene` |
| `mujoco/` | The same measured cell in MuJoCo on a laptop: `cell.py` loads the URDF, the four CAD bricks and the two measured cameras, `body.py` is the `Body` for TOUCH moves, the cup rule and `look` with the real arm's camera. A brick within the stud capture seats on the brick below. It uses `isaac/kinematics.py` and `isaac/touch.py` for the arm and the cup rule | `Body` |
| `fake/` | Alastair's pretend controller for moves (`body.py`), a pretend table of blocks and suction (`world.py`), and pretend webcams (`camera.py`) that draw the marker sheet and bricks from the camera files, for laptop runs and tests | `Scene` |
| `r2.py` | The `robot-loop` bucket in R2 | `TelemetrySink`, and a store for `bundles.py` |
| `alloy.py` | Alloy Storage, one indexed recording per run or kit session with a `metadata.json` of mission filters. Calls time out after 10 s with at most two attempts and repair interrupted uploads | none |
| `kit.py` | Alastair's kit folders on disk: run logs, capture sessions with their video, robot read-outs and #37 step folders | none; `import_kit` calls it |
| `local.py` | A folder laid out like the bucket, JSON-lines rows, policy files and saved bundles. `RowReader` reads a run's dated rows files, such as `runs/robot/2026-12-05.jsonl`, with no labels or reviews | `TelemetrySink`, `EpisodeReader`, and a store for `bundles.py` |
| `bundles.py` | Attempts and labels read back from raw bundles | `EpisodeReader` |
| `basin.py` | The Iceberg tables through Basin SQL | `EpisodeReader` |
| `antioch.py` | Running `lrmate_batch` on a session and reading its results, and downloading a batch run's archive and unpacking its bundles and rows | none; `sync_sim` and `triage` call it |
| `openai_llm.py` | OpenAI's Responses API: picks the newest GPT model the key lists and asks it for JSON that follows a schema. Reads `OPENAI_API_KEY` | none; `triage` calls it |
| `github.py` | git and `gh`: a draft pull request from files on a fresh branch off `origin/main`, made in a throwaway worktree, and issue comments | none; `triage` calls it |
| `composite.py` | Variant b0 of the photoreal experiment: a sim render's sheet, bricks and arm pasted on a real frame of its camera, the bricks recoloured in Lab to real brick statistics | none; `photoreal_relabel --variant b0` calls it |
| `chart.py` | The pitch chart as a PNG: the stack rate per version for each source, and step success per level | none; `report --chart` calls it |
| `net_policy.py` | The network policy in PyTorch, its training step, and loading `policies/v<N>.pt` | none; `local.load_policy` and `sim/rl.py` call it |

## Vision

`robot/vision.py` turns one frame from each camera into the bricks on the sheet, and `RobotBody.look` calls it.

- It returns one `Block` per brick it sees: the kind and colour from `blocks.json`, x and y in robot WORLD millimetres, the angle of the long side counter-clockwise from WORLD +x, and the top. A tower comes back as its top brick.
- The top is a level, not a free measurement. It is the kind's height above the plate or above a tower of known bricks from `blocks.json`, each at least as tall as it, so a khaki tall brick's top is 76.8, 153.6 or 230.4 and a yellow's is 38.4 up to 230.4 in steps of 38.4. A khaki tower's colour shows only on its top, so the level also keeps a two-khaki tower from fitting as one khaki on a yellow. A brick resting on its studs comes back at the seated level, so the real arm's stack run tells one from where the cup let go (`docs/specs/stacking.md`).
- Two fits of one kind whose tops share a level and whose centres are closer than 50 mm are one brick, so `look` keeps only the first.
- Two bricks of one colour side by side make a 128 mm square that can be split either way. When the colour doesn't show which way, `look` leaves both out and prints a warning, so the loop pauses for a reset.
- It needs a frame from both cameras, and each must show the sheet. Otherwise `look` raises `ValueError` naming the camera.
- It finds bricks by colour. `BANDS` in `vision.py` holds the khaki and yellow bands, measured on the real bricks, each a list of HSV boxes. Khaki has three: the lit top, a top in red light off a nearby box (H 8 to 9 at low S), and a top in shade (S 121 to 150 at V 65 to 100), which leaves out lit kraft card (S 125 to 140 at V 130 and up). A brick both cameras show is fitted to both. A brick one camera misses is fitted to the other alone (`one_view_fit`), only on the plate or as a tower top on the stack spot, and only when the missing camera sees no other colour there. A kind whose colour has no band, or two kinds of one colour, make `make_vision` raise.
- `robot/body.py` locks every webcam at focus 0, and each named camera at its own white balance and exposure from `COLOUR_LOCK` with gain 0, with DirectShow on Windows. The bands hold only at these settings, so pictures for tests are taken with them too.
- `Camera` asks each webcam for MJPG at 1920x1080 and 30 fps, warns when the driver grants less, and reports the granted fps in each camera's calibration in the bundle and in `look`'s output.
- `Camera` reads each webcam on its own thread and returns only a frame taken after the time asked for. On Windows, OpenCV's DirectShow `grab` waits for nothing and its first `retrieve` returns the frame held since the previous one, which can be minutes old, so the thread always keeps the second of two retrieves. `RobotBody` reads every camera at once, and `look` asks for frames from 0.25 s after the last move. Until the arm moves again, `snapshot` saves the frames the last look judged instead of reading the cameras again. After every move the body asks each camera for a frame from 0.25 s after arrival without waiting, encodes it on its own thread, and `images()` returns those of the moves between the last two snapshots as `move<NN>-<camera>.jpg`. A move that lowers or holds the gripping cup where the last move left it (the grip, and the held brick at its let-go height) waits for its frames before it returns and keeps them full size.
- `tests/test_vision.py` tests it on synthetic pictures from `fake/camera.py`, on the real shots in `tests/fixtures/arm/`, and on the labelled stack-spot after-frames in `tests/fixtures/stack_spot/`, where each label is the let-go point and seated top of the step's brick. Run them with `uv run pytest -q tests/test_vision.py`.

## Seeing in the pretend loop

`fake/camera.py`'s `make_eyes` draws both cameras' pictures of the pretend table and runs `make_vision` on them, so `World.seen` reports what the real vision finds rather than the true blocks plus a made-up bias. The pictures can come from cameras moved `moved_mm` off their files, with sensor noise and a brightness change, while vision still uses the files. A world without eyes keeps its bias and noise model.

- Positions come back within about 1 mm with the cameras where their files say, and still within a few millimetres with them moved 15 mm, because the sheet markers place the plate in every picture. Only the height correction uses a camera's pose.
- Khaki is the weak colour. With sensor noise of 6 grey levels, vision misses every khaki brick in the drawn pictures, while yellow holds; 5% less light with noise of 3 still finds them all.

## Seeing in the sim

`SimCell` draws the marker sheet from `vision.sheet_picture`, at `calibration/robot.json`'s sheet, so the files `antioch.yaml` syncs are enough. Its brick colours in `COLOURS` are linear and set so the render reads like the real bricks on camera, inside `vision.BANDS`. After `SimBody.see()`, `look` renders both cameras and runs `make_vision` through the camera files, and `vary` keeps the light fixed. `lrmate_look_check` measured 1.4 mm rms for yellow and 2.0 mm for khaki, with every brick found, against 0.3 mm in `fake/camera.py`'s drawn pictures.

A `World` with `vision_noise`, read from `calibration/vision_noise.json`, strays each block by its kind's measured bias and scatter and misses it at its rate, in place of `noise_mm`.

## Rules

- Import `robot_loop.domain`, `robot_loop.ports`, other adapters and the outside library. Never import `robot_loop.application` or `robot_loop.cmd`.
- If an adapter starts deciding things about blocks, moves or labels, move that logic into `robot_loop/domain/` with a test.
- `robot/` is the only code that may address `192.168.1.10`. Against the real arm only Alastair runs it, or his own Claude at the arm laptop when he asks it to, in T1 with him at the pendant holding the deadman and the e-stop in reach.
- A sink that is not R2 is best-effort: `Fanout` logs its failure and never raises it. `run_robot` puts its R2 uploads behind the run with `Behind`, which keeps a bundle locally when R2 fails, and waits for its queue before it closes its body and assembles and uploads the run to Alloy.
- A new adapter or port adds its row here and, if it has a command, to the root's "Running the loops".
- Test adapters against their stand-ins: `fake_robot.py` on a free port, recorded images, or a temporary folder. Tests never reach R2, Basin or Antioch.

## Network policies

A network policy lives in `policies/` as `v<N>.pt` beside a `v<N>.json` that names it under `network`. `local.load_policy(path)` returns a `NetPolicy` for such a file, which answers `correction(block)` and `place(kind, level)` like `Policy`. `local.latest_policy` gives only table policies, so the table learner never loads a network, and `local.latest_network` gives the newest network policy, and `cmd/train` numbers each new table policy past every version in the folder. To run a network on any body, pass its JSON path to `load_policy`.
