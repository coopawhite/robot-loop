# robot_loop/cmd/

Command-line entry points. Each one parses its arguments, builds the adapters it needs, and calls the application or the domain.

Run one from the repo root with `uv run python -m robot_loop.cmd.NAME`. A command that reads R2, Basin or Alloy loads secrets from `fnox.toml`. Every command takes `--help`.

| Command | What it does | Usage |
|---|---|---|
| `run_fake` | Runs rounds of evaluate, learn and retrain against the pretend arm and prints success per version. `--foundation` shares one camera correction across block kinds. `--see` finds the blocks with the real vision in drawn pictures of the real cell, about 2 s a look | `run_fake --task stack --rounds 4 --camera-error measured --foundation [--see --noise 2 --moved-mm 5]` after starting `fake_robot.py` |
| `look_eval` | Scores the real vision on drawn pictures of random tables and towers: found, missed and extra bricks, bias, and the x, y, top and yaw error per kind | `look_eval --scenes 20 [--moved-mm 10] [--noise 3] [--light 0.9]` |
| `run_robot` | Runs a policy version on the arm and publishes every attempt; attended unless `--auto` | `run_robot --policy policies/v1.json --suite test --task stack --cameras tests/fixtures/arm/scatter/cam_a.jpg,tests/fixtures/arm/scatter/cam_b.jpg` against `fake_robot.py`; Alastair's Claude adds `--address 192.168.1.10 --calibration calibration/robot.json --cameras 1,2` on the arm PC |
| `arm_forever` | Keeps the real arm in forever mode with no one at the laptop: each restart rebases onto `origin/main` (keeping the current code when that fails), takes `--policy` or else the newest table and the newest network policy in turn (the table policy when the network won't load), runs `run_robot --task stack --forever --n RUNS` against `192.168.1.10`, logs the commit, the policy and its kind to `runs/robot/forever.log`, and stops on `runs/robot/STOP` or when a run exits early | `arm_forever --runs 5 --cameras 0,1` |
| `look` | Prints the bricks the webcams see in robot WORLD millimetres, without talking to the controller | `look --cameras tests/fixtures/arm/scatter/cam_a.jpg,tests/fixtures/arm/scatter/cam_b.jpg [--save DIR]` |
| `camera_pose` | Fits a camera's pose to the A3 sheet's markers and writes its file; run it, with the sheet laid back in its place, after any camera moves | `camera_pose --camera cam_a [--device 0 \| --image shot.jpg]` |
| `camera_lens` | Fits a camera's lens to pictures of the tilted A3 sheet and writes its file | `camera_lens --camera cam_a [--images a.jpg b.jpg]` |
| `train` | Reads attempts and writes the next `policies/vN.json`, weighting real attempts above simulated ones. `--source` keeps only that source's attempts, and `--base` names the policy to build on instead of the newest one. `--foundation` shares one camera correction across block kinds | `train --from r2 --source robot --base policies/v0.json [--since TIME] [--weight robot=1 --weight sim=0.2] [--foundation]` |
| `report` | Prints success per source and version, then per version whether it is a table or network policy, the stack runs and rate, mean place error, reset steps and placed steps per level, and the top causes. `--source` reads only that source's attempts, so `--from r2 --source robot` reads only the arm's bundles, and `--from rows --root runs/robot` reads a run's dated rows files with no keys. Reading bundles prints how many it will read first. `--chart` also writes the pitch chart: one PNG with the stack rate per policy version for each source, and step success per level for the newest two versions of each source | `report --from r2 --source robot [--since TIME] [--chart runs/stack-chart.png]` |
| `query` | Runs one read-only SQL query against the robot tables | `query [--json] "SELECT ... FROM robot.episodes"` |
| `relabel` | Publishes a new label for an attempt; the newest label is the true one | `relabel ID CAUSE --by operator\|triage-agent [--outcome OUTCOME] [--note TEXT]` |
| `sync_sim` | Downloads a batch run's bundles from Antioch, uploads them to R2, and to Alloy when `ALLOY_API_KEY` is set, and keeps its episode rows in `runs/sim/` | `sync_sim RUN_ID` |
| `upload_bundles` | Uploads bundles saved in a local folder to R2, each manifest last | `upload_bundles runs/robot/telemetry` |
| `import_kit` | Turns Alastair's kit folders (run logs, capture sessions, read-outs, #37 step folders) into one session MCAP, prints the #61 topics it lacks, and with `--upload` puts it in R2 and Alloy | `import_kit FOLDER... [--attach FILE] [--upload]` |
| `backfill_alloy` | Pushes the attempts under R2 `raw/<source>/` to Alloy, `sim` by default, making the MCAP for a bundle that has none. `--dry-run` builds every recording and uploads none. Needs `ALLOY_API_KEY` | `backfill_alloy [--source sim] [--since 2026-12-05] [--dry-run]` |
| `replay_raw` | Sends every raw bundle in R2 through the pipeline again | `replay_raw [--source robot] [--since 2026-12-05]` |
| `triage` | Clusters failed attempts since the checkpoint in `runs/triage/` with their pick, landing, seat and camera errors, asks the newest GPT model for root causes and fixes, and logs the validated proposal to `runs/triage/TIME.json`. With `--antioch-session` it A/B tests the top policy fix on `lrmate_batch` (seed 7, at most 10 stack runs a side, explore 0), then opens a draft pull request labelled `stream:learning` when it wins beyond the noise, or comments on #104. Needs `OPENAI_API_KEY` | `triage [--since TIME] [--model NAME] [--proposal runs/triage/TIME.json --antioch-session ID]` |
| `measurements` | Prints the newest saved version of each measurements section from R2 as JSON | `measurements` |

`wiring.py` is not a command. It loads secrets from the environment, an optional `.env`, then fnox, and builds the reader and sinks the commands share.

## Looking at the bricks

Anyone may run `look` on saved pictures, because it never talks to the controller. Only Alastair's Claude, on the arm PC, runs it on webcams.

- On the arm PC, `uv run python -m robot_loop.cmd.look` reads the devices named in `calibration/cameras/cam_a.json` and `cam_b.json`, and `--cameras 1,2` picks other webcam numbers, in the order cam_a, cam_b. No other machine runs either form.
- `uv run python -m robot_loop.cmd.look --cameras tests/fixtures/arm/scatter/cam_a.jpg,tests/fixtures/arm/scatter/cam_b.jpg` runs it on a saved shot.
- `--save DIR` also writes one full-size frame per camera into DIR, and `--calibration` picks the calibration file, by default `calibration/robot.json`.
- A real shot becomes a test when its folder, holding `cam_a.jpg`, `cam_b.jpg` and a `positions.json` with a `bricks` list, goes into `tests/fixtures/arm/`.

## Running on the real arm

Alastair starts every command that moves the real arm, at the arm, with the e-stop in reach. His Claude follows the `arm-manual-test` and `arm-loop-test` skills in `.agents/skills/`, which hold the exact commands and checks. Each command is one line and runs from the repo root in PowerShell or a Unix shell.

- An attended stack run builds the tower from bricks standing on the free spots. Alastair types `yes` before each step, gives a cause for every step that isn't placed (Enter takes the judge's suggestion), and checks by eye whether each brick sits flat, because `look` reports tops only at whole brick heights. A step that let its brick go more than 6 mm from the brick under it is judged `not_seated`, and so is one he labels `not_seated`; the run then shows the moves that pick the brick up and set it down on the brick under it, and waits for `yes`, once per step: `uv run python -m robot_loop.cmd.run_robot --policy policies/v0.json --suite test --task stack --address 192.168.1.10 --calibration calibration/robot.json --cameras 1,2`. `--task unstack` takes a full tower down onto the free spots.
- Before the first move of a stack or unstack run, `run_robot` looks once and checks the cell: every brick of the tower is seen the right number of times, every brick is in the work area, no two bricks are closer than 80 mm, and the stack spot is clear for a stack run or holds the full tower for an unstack run. It prints one plain line per problem. Attended, it looks again after each Enter and stops on `q`. Unattended, it stops before moving.
- An unattended run adds `--auto` and runs `--n` cycles of a stack run and an unstack run. It checks that the controller is ready before each step, and pauses for Alastair to stand the bricks on the free spots when a run stops early.
- `--forever` (with `--task stack`) asks nothing, not even to start. It looks, resets the cell itself from whatever is there (part towers taken down top first, bricks too close to the stack spot or to each other moved to random clear places in the work area at Y 540 or less), checks the cell, runs a stack run, and repeats for `--n` stack runs or until the STOP file. Reset steps are attempts with task `reset` and the note `reset seed N`. A failed stack run goes straight to the next reset. Every move past the limit box is refused. When the controller isn't ready it waits, asking again every 5 s, and carries on. It stops, exiting with 1, when a camera is lost or 5 resets in a row leave the cell unusable (`docs/specs/stacking.md`, Forever mode).
- `arm_forever` restarts `run_robot --forever` after every `--runs` stack runs, with the newest code from `origin/main`. Without `--policy`, restarts take the newest table policy and the newest network policy in turn, going by the last restart in `runs/robot/forever.log`. A network policy needs PyTorch in the venv; when it won't load, the restart logs a warning and runs the table policy. Alastair starts it himself, at the arm: `.venv\Scripts\python.exe -m robot_loop.cmd.arm_forever --runs 5 --cameras 0,1`.
- When a camera gives no picture, an attended run waits for Enter to look again, and an unattended run looks again three times, 2 s apart. Either way, a run that gives up stops cleanly. A step whose moves all arrived stays unjudged, and its moves go to `runs/robot/interrupted.jsonl`. When the arm moved during that step, the run says that the cup may still hold a brick and that `CUP_OFF.bat` in the arm kit releases it.
- The stack spot, the free spots and the park pose come from `stack`, `targets` and `park` in the calibration file. With a park pose, each step ends with the empty cup there, clear of both cameras, before they look.
- Creating `runs/robot/STOP` ends an unattended run after the current stack and unstack cycle: `uv run python -c "open('runs/robot/STOP', 'w').close()"`. Anyone may create it, because it never moves the arm.
- On the arm laptop, which has no keys, `uv run python -m robot_loop.cmd.report --from rows --root runs/robot --source robot` compares the policy versions from the dated rows files in `runs/robot/`.
- `report` and `train` read the stack steps from the R2 bundles with `--from r2`. The tables carry the stack columns only once #17's stream rebuild has run.
- Against the pretend arm, run `python vendor/lr_mate_starter/python/fake_robot.py --port 18080` and pass `--address 127.0.0.1:18080`. Pass picture files to `--cameras` in place of webcam numbers. Anyone may do this. Its attempts go to R2 as source `fake` when fnox holds the R2 keys.

## Rules

- Keep commands to wiring. A loop worth testing goes in `robot_loop/application/`, and a rule goes in `robot_loop/domain/`.
- Every command opens with a docstring of at most two lines plus one usage line. Secrets come from the environment, an optional `.env`, then fnox.
- `run_robot` is the only command that talks to the real arm, and `arm_forever` only starts it. Only Alastair's Claude runs it against `192.168.1.10`, and Alastair starts `--auto`, `--forever` and `arm_forever` himself.
- A new or changed command updates its row here and the root's "Running the loops".
