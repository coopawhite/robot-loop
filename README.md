# robot-loop

A FANUC LR Mate 200iC/5L picks and places coloured blocks with a suction cup, and gets better from its own attempts. One loop runs on three bodies: the real arm, a pretend arm on your laptop, and a simulated arm on Antioch's cloud GPUs. Every attempt is logged the same way, and each new policy version is trained on all of them.

**Only Alastair, or his own Claude at the arm laptop when he asks it to in T1 with him at the pendant holding the deadman and the e-stop in reach, moves the real arm.** No other agent talks to `192.168.1.10`, and Alastair starts unattended runs himself. Build and test against the pretend arm and the simulator, then hand working code to him.

## Shared roadmap and activity

Run the dashboard locally with Python 3.12 and Git; no Cloudflare deployment or `gh` login is needed:

```bash
git fetch origin +refs/heads/dashboard-data:refs/remotes/origin/dashboard-data
python3 site/dashboard.py local
```

Open http://127.0.0.1:8765/. Keep the server running: the page rereads the fetched snapshot every fifteen seconds. In a normal clone, subsequent `git fetch origin` updates it; single-branch clones should repeat the explicit fetch above. Offline viewing uses the last fetched snapshot and displays its age. Fetch updates data; pull current `main` to update the UI code.

Open the [team dashboard](https://robot-loop-plan.cooperjwhite0.workers.dev/dashboard/) for workstream gates, explicit assignees, open PRs, blockers and recent activity. Everyone's agents should read it at session start alongside their labelled GitHub issues; [AGENTS.md](AGENTS.md) contains that startup instruction.

The [machine-readable snapshot](https://raw.githubusercontent.com/coopawhite/robot-loop/dashboard-data/data.json) is refreshed by the [Dashboard snapshot workflow](https://github.com/coopawhite/robot-loop/actions/workflows/dashboard.yml) on main pushes, issue/comment and PR changes, plus a five-minute schedule. Check its last-success timestamp; GitHub schedules can run late. Source, local preview and publishing instructions are in [site/AGENTS.md](site/AGENTS.md), with the contract in [docs/specs/dashboard.md](docs/specs/dashboard.md).

## Set up

You need [uv](https://docs.astral.sh/uv/getting-started/installation/) and an accepted Antioch invite.

```bash
git clone git@github.com:coopawhite/robot-loop.git
cd robot-loop
uv sync
uv run antioch auth login
uv run antioch auth switch --org org_HnzN6KJUhcYpReO2
uv run antioch session new                    # your own session in the team's project, from antioch.yaml
uv run pytest -q
```

## Secrets

`fnox.toml` encrypts secrets with age to the GitHub SSH keys named in that file. Install [fnox](https://fnox.jdx.dev/guide/installation.html) 1.51 or newer, and point it at the matching private key. The private key must have no passphrase.

macOS:

```bash
brew install fnox
export FNOX_AGE_KEY_FILE=~/.ssh/id_ed25519
```

Windows, in PowerShell:

```powershell
scoop install fnox
$env:FNOX_AGE_KEY_FILE = "$env:USERPROFILE\.ssh\id_ed25519"
```

`mise use -g fnox` installs the same program on either system. Commands that publish or query read `fnox.toml`, including `ALLOY_API_KEY`. With that key set, each attempt is written to R2 and pushed to Alloy.

## Run the loop on your laptop

```bash
python3 vendor/lr_mate_starter/python/fake_robot.py --speed 50    # in one terminal
uv run python -m robot_loop.cmd.run_fake --rounds 4                  # in another
```

It drives Alastair's pretend controller over the real robot's web protocol, with a camera that is secretly 6 mm off, and prints the success rate of each policy version as it learns the correction.

## Set up the cameras

Each webcam has a file, `calibration/cameras/<name>.json`, holding its device number, its lens and its pose in robot WORLD millimetres. The sim's cameras read the same files. With the A3 sheet in place, fit each camera's pose to the sheet's markers:

```bash
uv run python -m robot_loop.cmd.camera_pose --camera cam_a                # a camera that has a file
uv run python -m robot_loop.cmd.camera_pose --camera cam_c --device 2     # a new camera
```

The lens starts as the C920's published one. If `camera_pose` reports the markers more than 2 mm off, fit the lens with `uv run python -m robot_loop.cmd.camera_lens --camera cam_a`, tilting the sheet 30 to 45 degrees a new way for each of about ten pictures, and then fit the pose again. Opening a camera turns its autofocus off and fixes its focus, or warns that the driver would not.

## Run the real arm (Alastair only)

```bash
uv run python -m robot_loop.cmd.run_robot --policy policies/v0.json --suite test \
  --address 192.168.1.10 --calibration calibration/robot.json --cameras 0,1 --auto
```

`calibration/robot.example.json` shows the file: where the A3 sheet sits in robot WORLD, the limit box the laptop enforces, and the drop spots. `--cameras` takes webcam numbers or image files, so the same command runs against the pretend controller with `--cameras some_scene.png`. With `--auto` the run starts once the table is reset and then resets itself: each attempt places the block on a free target, where the next attempt picks it up. It pauses for a reset when no block is in view, when the robot needs attention, or after three attempts in a row cannot move, and `touch runs/robot/STOP` ends it after the current attempt. Without `--auto`, each attempt shows its moves and waits for `yes`, then shows the judged outcome for Enter or a different outcome. Every attempt is published to R2, or to `runs/robot/telemetry/` when the upload fails.

## Run the arm on Antioch

```bash
uv run antioch scenario run lrmate_model_check lrmate_touch_moves lrmate_pick_place --no-stream
uv run antioch scenario run lrmate_batch --set attempts=200 --no-stream --timeout 1h
uv run python -m robot_loop.cmd.sync_sim RUN_ID      # the batch's bundles to R2 and Alloy, its rows to runs/sim/
```

`lrmate_batch` runs `robot_loop.application.attempt.attempt` through the simulated arm with a random block, colour, pose, light, camera pose and a hidden camera error, at about 1.7 s an attempt. It saves every attempt's bundle in the run's `bundles.tar.gz`; R2 credentials stay on your laptop because Antioch's secrets are shared with every team.

Open [Mission Control](https://console.antioch.com/?org_id=org_HnzN6KJUhcYpReO2) to see runs, their checks and pictures. The account has one session at a time, so check `uv run antioch session list` before starting work and release what you no longer use.

## Reading the code

The code is one package, `robot_loop/`, in five layers. Each layer imports only the layers beneath it, so you can read from the bottom up and never need anything above.

```text
robot_loop/
  domain/        the rules, as plain data and pure functions
  ports.py       what the loops need from the outside world
  application/   the loops that drive an arm and publish what happened
  adapters/      the outside world: the arms, R2, Basin, local files, Antioch
  cmd/           command-line entry points that wire adapters into the loops
```

Start with one attempt, because everything else repeats it or reads it back.

1. `robot_loop/domain/model.py` defines the data: a `Block` the cameras see, the `Target` to place it on, the `Correction` the policy adds, and the `Episode` that records one attempt.
2. `robot_loop/domain/moves.py` turns a block, a target and a correction into seven moves: rise, hover, press, lift, carry, place and leave.
3. `robot_loop/ports.py` defines the `Body` every arm provides: `look`, `move`, `snapshot`, `state` and `images`. Each arm fills `state` with what it can report, such as its tool pose and joints.
4. `robot_loop/application/attempt.py` runs those seven moves through a `Body`, then asks `robot_loop/domain/judge.py` what happened.
5. `robot_loop/domain/mcap_episode.py` records the attempt in MCAP on open schemas, `robot_loop/domain/bundle.py` lays it out as files, and `robot_loop/application/publish.py` sends them to R2 with the manifest last.

Then read how the loop learns. `robot_loop/domain/policy.py` holds one correction per block kind, and `robot_loop/domain/learn.py` averages the corrections of the attempts that worked, weighting real attempts above simulated ones. `robot_loop/domain/labels.py` holds the rule that the newest label of an attempt is the true one.

Then read the loops that run many attempts. `robot_loop/application/batch.py` runs randomised attempts on the pretend or simulated arm, and `robot_loop/application/robot_run.py` runs a policy on an arm, attended or unattended.

The adapters are the last thing to read, and you only need the one you are working on. `robot_loop/adapters/robot/` is the real arm and its cameras, `isaac/` is the simulated arm, and `fake/` is the pretend arm. `r2.py` and `local.py` store bundles, and `bundles.py` and `basin.py` read attempts back. Each command in `robot_loop/cmd/` is a short file that builds adapters and calls one loop, so it shows how the pieces connect.

## Where things are

| Folder | What it holds |
|---|---|
| `robot_loop/` | The code, as above |
| `sim/` | Antioch scenarios, which drive the simulated arm through the same loops |
| `pipeline/` | The Cloudflare Worker that turns bundles into tables |
| `tests/` | One test per rule, plus `test_architecture.py`, which enforces the layers |
| `calibration/` | Sheet position, limit box and drop spots for the pretend and real arms |
| `policies/` | Policy files; `v0.json` trusts the cameras exactly |
| `runs/` | One JSON line per attempt, from every body |
| `docs/specs/` | The contracts the code builds towards, each with its checks |
| `site/` | The team site at https://robot-loop-plan.cooperjwhite0.workers.dev: the process for the day, onboarding, and the plan; deploy it with `site/deploy.sh` |
| `docs/orchestration.md` | The plan for the day: state, blockers, workstreams and how workers run |
| `vendor/lr_mate_starter/` | Alastair's starter pack: handover notes, robot client, pretend controller, URDF |

Agents read `AGENTS.md` and the skills in `.agents/skills/`, which include Antioch's own skills and the `sim-keeper` and `robot-triage` loops.
