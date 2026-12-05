# robot-loop

A FANUC LR Mate 200iC/5L picks and places coloured blocks, and learns from its own attempts. The same loop runs on the real arm and in Antioch's cloud simulator.

## The one rule

Only Alastair's own Claude, the one working with him at the arm laptop, may move the real arm or talk to the robot at `192.168.1.10`, and only when Alastair asks it to in that session, with the controller in T1 and Alastair at the pendant holding the deadman and the e-stop in reach. No other agent or stream moves the arm or talks to `192.168.1.10`. Alastair starts every unattended (`--auto`) run himself. Agents write and test robot code against `vendor/lr_mate_starter/python/fake_robot.py`, which listens on `127.0.0.1:8080`.

Only Alastair's Claude, on the arm PC, opens camera devices. Every other agent runs `look`, `run_robot` and the arm skills against saved pictures, such as `tests/fixtures/arm/` or a shots folder, and never against a device number, because on a laptop device 0 or 1 is its own webcam. `look` with no `--cameras` opens the devices in the camera files, so always pass picture files.

## Where code goes

The code is one package, `robot_loop/`, in the ports-and-adapters layers of the Go services in the monorepo. Each layer may import only the layers beneath it, and `tests/test_architecture.py` enforces it.

| Folder | Holds | Imports |
|---|---|---|
| `robot_loop/domain/` | The rules: blocks, attempts, labels, the move plan, the judge, the policy and learner, bundle layouts | The standard library, the domain, and pure helpers such as `mcap` |
| `robot_loop/application/` | The loops: one attempt, a batch, a run on the arm, publishing | The domain and the ports |
| `robot_loop/ports.py` | What the application needs from outside: `Body`, `Scene`, `TelemetrySink`, `EpisodeReader` | The domain |
| `robot_loop/adapters/` | One module or folder per outside thing: `robot/`, `isaac/`, `fake/`, `r2.py`, `local.py`, `bundles.py`, `basin.py`, `antioch.py` | The domain, the ports, other adapters and that thing's library |
| `robot_loop/cmd/` | Command-line entry points that wire adapters into the application | Anything |
| `sim/` | Antioch scenarios, which are entry points like `cmd/` | Anything |
| `pipeline/` | The Cloudflare Worker and the table schemas, in TypeScript | Its own packages |

To decide where new code goes, ask two questions. Does it talk to the outside world? Then it is an adapter behind a port in `robot_loop/ports.py`, or wiring in a command. If not, does it drive a body or a sink? Then it is a use case in `robot_loop/application/`. Everything else is a rule in `robot_loop/domain/` and gets a test. Each folder has its own `AGENTS.md` with the details.

## Coding standards

- Keep the domain pure. Domain functions take values and return values; they never read the clock, the network, files or environment variables. Input and output live in adapters and commands.
- Write the plainest code that works: small functions, frozen dataclasses for data, no classes where a function will do, no frameworks.
- A file or docstring opens with at most two lines saying what it is. An inline comment is one line stating a fact the code can't show, such as an outside system's behaviour. Comments never explain why a choice was made and never describe history; the pull request does that.
- Write each thing as it is: no dead code, no commented-out code, no "previously" notes, no flags kept for old behaviour.
- Test the code, not the data. Each rule gets one test, parametrized for its cases. A test that guards a failure must fail when the code it guards is broken. Don't write tests that restate a config or data file.
- Python 3.12, `uv` for dependencies, `ruff` for lint and format, `pytest` for tests. In `pipeline/`, `pnpm`, `vitest` and `tsc`.
- Data is append-only. Attempts, labels and reviews are never edited; a correction is a new row. Stream schemas can't change in place, so a schema change goes through `scripts/cloudflare/setup.sh streams --drop-tables` and then `replay_raw`.
- Never commit `.env`, keys or tokens, and never print them.

## How changes land

Branch from `main`, keep `uv run pytest -q` and `uv run ruff check .` green (and `pnpm test` and `pnpm check` in `pipeline/` when you touch it), and open a pull request with `gh pr create --draft`. Pull request titles are Conventional Commits, such as `feat: stack task` or `fix(sim): camera clip plane`. The specs in `docs/specs/` are the contracts; change the spec in the same pull request as the code.

When the pull request is ready, mark it ready with `gh pr ready` and add the `needs-review` label. The orchestration agent reviews it and leaves its review as a comment. Fix what the review asks for, then squash-merge with `gh pr merge --squash --delete-branch`. A pull request that only changes docs merges without a review.

A pull request that adds or changes a command, a scenario, a calibration file, a skill or a team process also updates the `AGENTS.md` of each folder it touches, and the root's "Running the loops", in the same pull request.

A pull request changes `uv.lock` only when it changes the dependencies in `pyproject.toml`. Some machines' uv settings rewrite `uv.lock` with `exclude-newer` and older package versions on any `uv run`, so run uv with `UV_FROZEN=1`, stage files by name and never with `git commit -a`, and run `git checkout origin/main -- uv.lock` before committing.

## Team process

- Streams talk through GitHub issues labelled `stream:<name>`, never through chat or by editing each other's files.
- Every issue is assigned to the person doing it, with `--assignee`. The assignee acknowledges the issue and posts updates on it.
- To ask another stream for something, open an issue with `gh issue create` and the stream's label. Write what is needed and why in two or three sentences, and link the pull request or file it concerns.
- At the start of every session, and after every merge, read the open issues for your stream with `gh issue list --label stream:<name>`. Reply on the issue, and close it from the pull request that does the work with `Closes #N`.
- Also read the [shared roadmap and activity dashboard](https://robot-loop-plan.cooperjwhite0.workers.dev/dashboard/) at session start and before a hand-off. Agents can fetch its [JSON snapshot](https://raw.githubusercontent.com/coopawhite/robot-loop/dashboard-data/data.json). Check `health` and `last_success`, then follow the linked issues and PRs; a snapshot is not proof of current ownership, deployment or hardware verification.
- Add the `blocked` label to an issue that stops your stream, and say in it what would unblock you.
- Alastair's Claude is Claude Desktop with screen control, not Claude Code, so it may not load `.agents/skills/`. Every instruction to him on an issue is a numbered list of one-line PowerShell commands to paste in order, run from the robot-loop folder, with what to post back. It never says only "run the arm-manual-test skill".
- The orchestration agent reviews every code pull request before it merges. Docs-only pull requests merge without review.

## Read first

- `site/public/index.html` is the team's process for the day: who owns each step and the two hand-off messages. Alastair's Claude follows the `arm-update`, `arm-manual-test` and `arm-loop-test` skills in `.agents/skills/`.
- `site/public/dashboard/` is the shared roadmap and repository activity UI; `docs/specs/dashboard.md` defines its evidence and publishing contract. Keep assignments, `stream:*` labels, blockers and hand-off evidence current on GitHub so people and agents see them there.
- `docs/orchestration.md` is the starting point on the day: state, blockers, workstreams and how to run workers. `docs/decisions.md` records what the project is built on, and `docs/workstreams/` holds a brief per workstream.
- `docs/research/` holds one folder per research topic, with its notes and everything the research relied on.

- `vendor/lr_mate_starter/PROJECT_HANDOVER.md` describes the project, the hardware and what is proven.
- `vendor/lr_mate_starter/HANDOVER_FOR_YOUR_CLAUDE.md` describes the register protocol, coordinates, the browser simulator and the markers.
- `vendor/lr_mate_starter/cell_model/` holds the arm and cell as a URDF with meshes, for Antioch.

## Running the loops

Each loop below is a list of commands to run in order from the repo root after `uv sync`. Commands that publish or query load secrets from `fnox.toml`.

### The shared roadmap

For a Cloudflare-independent local dashboard (Python 3.12 and Git), run:

```bash
git fetch origin +refs/heads/dashboard-data:refs/remotes/origin/dashboard-data
python3 site/dashboard.py local
```

Open `http://127.0.0.1:8765/`. The running page reads `origin/dashboard-data` every fifteen seconds, so `git fetch origin` updates its data in normal clones. In single-branch clones, repeat the explicit fetch command. The server can remain offline between fetches; timestamps still show snapshot age. Fetch does not update UI code or collect new GitHub evidence; pull `main` for UI changes.

Anyone can view https://robot-loop-plan.cooperjwhite0.workers.dev/dashboard/ and its linked JSON without credentials. `.github/workflows/dashboard.yml` refreshes the `dashboard-data` branch on main pushes, issue/conversation-comment updates, PR changes, a five-minute schedule and manual dispatch. GitHub schedules can be delayed; use the snapshot's timestamps. If data is stale and no collection is running, use `gh workflow run dashboard.yml` and verify `last_success` advances. To collect and preview locally on Linux with an authenticated `gh`:

```bash
python3 site/dashboard.py collect
python3 site/dashboard.py serve --port 8765
```

Open `http://127.0.0.1:8765/?source=local`. Publish UI changes with `site/deploy.sh`; snapshot-only refreshes need no Cloudflare deployment. `site/AGENTS.md` lists the checks and publishing procedure.

The shared workflow uses `collect --min-interval 300` to coalesce requests within five minutes of the last attempt. A skipped request preserves the snapshot's health and timestamps. Local `collect` without that option always attempts collection.

PR activity passes through `.github/workflows/dashboard-pr-event.yml`, a no-permission notifier; its completion requests a fresh collection from trusted `main`. `gh workflow run dashboard-pr-event.yml` checks that notification path.

### The fake arm

Anyone may run it. It needs no credentials and writes to `outputs/fake/`.

```bash
python3 vendor/lr_mate_starter/python/fake_robot.py --speed 50    # in one terminal
uv run python -m robot_loop.cmd.run_fake --task stack              # in another
```

It prints the stack rate for each policy version as it learns. Add `--foundation` to share one camera correction across block kinds, and `--camera-error measured` for the arm's tool offset. Add `--publish r2` to send the attempts to R2. Add `--see` to find the blocks with the real vision in drawn pictures of both cameras, instead of reading their true places, or `--vision-noise calibration/vision_noise.json` for the noise that vision measured in the sim, at full speed. `robot_loop/cmd/AGENTS.md` lists every option.

`look_eval` scores that vision on drawn pictures of random tables, and needs no fake arm:

```bash
uv run python -m robot_loop.cmd.look_eval --scenes 20 --noise 3
```

### The local cell

Anyone may run it. MuJoCo loads the measured cell on this machine. It needs no Antioch session and no credentials.

```bash
uv run python -m robot_loop.cmd.run_mujoco
```

It prints the cup tip against the URDF at each pose in `sim/expected_poses.json`, the plate height, the drift of a 100 mm square, and how far a tower of a D7 on a D7 with a D2 on top settles from seated. `--stack` scatters the four bricks and builds towers through the same stack run as the arm, with policy v0 unless `--policy` names one. `policies/v16.json` is the local seed-7 place, a −1.05 mm shift in Y on levels 1 to 3. The hidden camera is the real arm's, drawn once per batch around its measured bias, with that arm's look noise. A brick landing within 4.75 mm of the brick below seats on it. `--policy` selects a policy file and `--explore` adds a random poke to each pick. `--anywhere` stands the bricks at random spots on the sheet. `--view` opens the MuJoCo window on the finished pose. `--stack --view` plays the attempt in the window, and the dome light and both measured cameras take the same nudge as an Isaac batch. `robot_loop/cmd/AGENTS.md` lists the options.

### The sim on Antioch

Anyone may run it. Everyone uses their own Antioch login and one session of their own for the sitting, in the team's one project in `antioch.yaml`, and releases it when their runs end. A new session's first run spends about five minutes compiling shaders, and later runs on it skip that.

```bash
uv run antioch session new --idle-timeout 45m
uv run antioch scenario run lrmate_cell_check --no-stream --session SESSION_ID
uv run antioch scenario run lrmate_batch --set task=stack --no-stream --timeout 1h --session SESSION_ID
uv run antioch session release SESSION_ID
uv run python -m robot_loop.cmd.sync_sim RUN_ID
```

`lrmate_look_check` scores the real vision on the sim's rendered frames, and `--set see=true` makes a batch pick from what that vision sees:

```bash
uv run antioch scenario run lrmate_look_check --set scenes=10 --no-stream --session SESSION_ID
uv run antioch scenario run lrmate_batch --set task=stack --set see=true --no-stream --timeout 1h --session SESSION_ID
```

`lrmate_cell_check` must pass before a batch is worth running. `lrmate_batch` saves its bundles in the run's `bundles.tar.gz`, and `sync_sim` takes the `RUN_ID` of that run, uploads the bundles to R2 and each completed batch to Alloy when `ALLOY_API_KEY` is set, and keeps the episode rows in `runs/sim/`. `--set camera=real` hides the real arm's measured camera error from `cell/noise_model.json` in place of the seeded one. Each stack cycle starts from a new layout drawn from the seed, with every brick up to 20 mm and 30 degrees off its free spot; `--set layout=anywhere` places them anywhere clear on the sheet, and `--set layout=fixed` stands them on the free spots to reproduce runs from before layouts. `sim/AGENTS.md` lists the scenarios, and `docs/specs/sim.md` lists their checks.

The network policy trains and is evaluated in the sim too. `rl_train` saves `v1.pt` and `v1.json` as the run's artifacts, and `rl_stack_eval` compares version 0 with that policy on the full arm. `sim/AGENTS.md` gives their parameters and how to fetch the files.

```bash
uv run antioch scenario run rl_train --set episodes=3000 --set seed=1 --timeout 1h --no-stream --session SESSION_ID
uv run antioch scenario run rl_stack_eval --set seed=7 --set cycles=30 --set policy=policies/v4.json --timeout 75m --no-stream --session SESSION_ID
```

### The regression suite

`docs/suite.md` holds every suite run, one row per version, cell and run. A cell is a seed, a camera (`look`, the real arm's camera error, or `servo`, the 8 to 12 mm marker bias), a layout and a physics setting; `robot_loop/domain/suite.py` freezes them, and its default cells use the `jittered` layout. Seeds 1 to 11 are the training bank and 12 to 21 the regression bank: `lrmate_batch` prefixes a regression-bank batch's id with `regression-`, and `train` leaves those attempts out. `suite` runs a policy through every cell on one session, one `--rows` row per cell, appends the results and prints the gate against the incumbent: promote only when, in every cell the incumbent ran, the candidate's Wilson lower bounds on towers and on level 0 placed are at least the incumbent's. It publishes each training-bank run as `sync_sim` does, and triage publishes both A/B arms, so every training-bank attempt run on Antioch reaches R2, the tables and Alloy; a failed upload prints its `sync_sim RUN_ID` to retry. Regression-bank runs keep their bundles on Antioch only. A regression seed whose attempts someone has looked into moves to the training bank, and a fresh seed takes its place.

```bash
uv run python -m robot_loop.cmd.suite policies/vN.json --antioch-session SESSION_ID [--seeds 7,12,13] [--n 10]
uv run python -m robot_loop.cmd.suite policies/vN.json --incumbent M    # the gate from the table alone
```

### Triage with an OpenAI model

The fast failure loop; Alloy's daily digest on #104 is the backstop. `triage` clusters the failed attempts since its checkpoint in `runs/triage/`, sends them with the known causes, the rules, its earlier rounds in `runs/triage/` and the suite's verdicts from `docs/suite.md` to the newest GPT model the key can use, and writes the validated proposal to `runs/triage/TIME.json`. With `--antioch-session` it A/B tests the top policy fix on `lrmate_batch` against the base policy, then opens a draft pull request when the change wins beyond the noise, or comments the result on #104.

```bash
OPENAI_API_KEY=$(security find-generic-password -s robot-loop-openai -w) uv run python -m robot_loop.cmd.triage
uv run python -m robot_loop.cmd.triage --proposal runs/triage/TIME.json --antioch-session SESSION_ID
```

`triage_loop` runs that loop after every finished run. Each minute it looks for the team's finished `lrmate_batch` and `rl_stack_eval` runs and the real arm's new bundles, publishes the training-bank runs, and runs one round: the diagnosis, the A/B on a session it starts for itself and releases on exit (or, when the login has no session free, queued on its ready session, which it leaves running), the regression suite gate, then a draft pull request or a comment on #104. Runs that triage and the suite launch (`origin` set) and regression-bank seeds start no round, and runs that finish during a round join the next. Start it once, on one machine, and stop it with Ctrl-C:

```bash
OPENAI_API_KEY=$(security find-generic-password -s robot-loop-openai -w) fnox exec -- uv run python -m robot_loop.cmd.triage_loop
```

### Training

Anyone may run it. It reads the attempts' bundles from R2, so the batches must have synced first. `robot.episodes` carries the stack columns only once #17's stream rebuild has run, so stack training reads `--from r2`.

```bash
uv run python -m robot_loop.cmd.train --from r2
uv run python -m robot_loop.cmd.report --from r2 --source sim
uv run python -m robot_loop.cmd.report --from basin
uv run python -m robot_loop.cmd.margins --from r2 --batch eb372cac
```

`report --from r2` reads every bundle in R2, one by one, and prints how many it will read first. `--source` limits it to one source's bundles. `report --from basin` reads the tables in seconds.

`train` writes the next `policies/vN.json`, weighting real attempts above simulated ones. `--foundation` shares one camera correction across block kinds, so a kind with too few attempts of its own starts from what the others taught. The real arm's versions come from `train --from r2 --source robot --base policies/v0.json`, and later rounds use the newest real-only version as `--base`. `--base` also keeps a sim version from building on a network policy. `report --from r2 --chart runs/stack-chart.png` also writes the pitch chart, a PNG with the stack rate per policy version for each source and step success per level for the newest two versions of each source. `report` prints success per source and policy version, then a table of the stack rate and placed steps per level for each version. A version is better when its stack rate beats the one before it from the same source. Commit the new policy file in a pull request, following `policies/AGENTS.md`, which says which versions the real arm may run. `sim/AGENTS.md` shows how to train from one sim batch's bundles with `--from local`, and how to evaluate the result.

`margins` reads the sim stack bundles and prints how much room each step had left: the cup room at the pick from the true brick, and the judge's place and seat limits. It counts near misses, steps that passed with under 20% of their room left, and whether they come before failures (#153).

### The real arm

Only Alastair's Claude, at the arm laptop, runs these, and only when Alastair asks in that session, with the controller in T1 and Alastair at the pendant holding the deadman and the e-stop in reach. The `arm-update`, `arm-manual-test` and `arm-loop-test` skills in `.agents/skills/` are the steps.

```bash
uv run python -m robot_loop.cmd.look --cameras 1,2
uv run python -m robot_loop.cmd.camera_pose --camera cam_a
uv run python -m robot_loop.cmd.run_robot --policy policies/v0.json --suite test --task stack --address 192.168.1.10 --calibration calibration/robot.json --cameras 1,2
```

Alastair, as the operator, chose to run sim-trained policies on the real arm, so it runs table policies trained in the sim and network policies as well as `v0`. For runs with no one answering anything, Alastair starts forever mode himself: `uv run python -m robot_loop.cmd.arm_forever --runs 5 --cameras 0,1` restarts `run_robot --task stack --forever` with the newest code after every 5 stack runs. Forever mode resets the cell itself before each stack run, takes any tower down, puts the bricks in random clear places, and records those steps as `reset` attempts. Without `--policy`, `arm_forever` takes the newest table policy and the newest network policy in turn, one per restart, and logs which to `runs/robot/forever.log`; a network policy that won't load, such as when the venv lacks PyTorch, gives way to the table policy with a warning. `uv run python -m robot_loop.cmd.report --from rows --root runs/robot --source robot` compares the versions from the laptop's own rows without any keys: per version, table or network, the stack runs, the stack rate, mean place error, reset steps and steps placed per level.

`look` prints the blocks the webcams see and never talks to the controller. Dry runs on any other machine pass pictures instead, as in `--cameras tests/fixtures/arm/scatter/cam_a.jpg,tests/fixtures/arm/scatter/cam_b.jpg`. `camera_pose` refits a camera to the A3 sheet's markers whenever a camera has moved. The `run_robot` command above is the attended run: it shows each attempt's moves and waits for `yes`, then shows the judged outcome. A stack step onto a brick that the cup let go more than 6 mm from that brick, or that Alastair labels `not_seated`, is picked up and set down on the brick under it once, as its own attempt; attended, the run shows those moves and waits for `yes`. After an attended run goes well, Alastair starts the same command with `--auto` himself, and the arm then resets itself between attempts. An unattended stack run cycles a stack run and an unstack run, and `--n` sets the number of cycles.

Between steps the arm moves to the park pose in `calibration/robot.json`, where it is clear of every camera, so the judge sees the whole table. `uv run python -c "open('runs/robot/STOP', 'w').close()"` ends an unattended run after the current attempt or cycle, and the file must be deleted before the next run. Every command here is one line, so it runs in PowerShell on the arm laptop. Attempts land in `runs/robot/` and are published to R2, or kept in `runs/robot/telemetry/` for `upload_bundles` when the upload fails. Every stack or unstack run appends why it stopped or paused to `runs/robot/stops.jsonl`.

### Photoreal sim frames (experiment)

Anyone may run these on finished sim batches; `photoreal` spends OpenAI credit, so estimate from its `usage.jsonl` first. `photoreal_relabel` takes the attempts' seen bricks and outcomes from `look` on the translated frames, and `real_check` scores the trained policy against the real arm's landed steps beside v0 and the real-trained versions.

```bash
OPENAI_API_KEY=$(security find-generic-password -s robot-loop-openai -w) uv run python -m robot_loop.cmd.photoreal BUNDLES --refs REAL_SHOTS... --out FRAMES --when before after
uv run python -m robot_loop.cmd.photoreal_relabel BUNDLES --frames FRAMES --out OUT
uv run python -m robot_loop.cmd.train --from local --root OUT --base policies/v0.json --policies SCRATCH
uv run python -m robot_loop.cmd.real_check policies/v0.json policies/v12.json SCRATCH/vN.json
```

### Publishing and the tables

Every attempt is a bundle in the `robot-loop` R2 bucket, and the pipeline Worker turns each bundle into rows in `robot.episodes`, `robot.frames` and `robot.reviews`. Commands that publish read `R2_*`, `WRANGLER_BASIN_SQL_AUTH_TOKEN` and `ALLOY_API_KEY` from `fnox.toml`. `ALLOY_API_KEY` adds a whole-run MCAP to Alloy after the arm's attempt loop has finished. `backfill_alloy` assembles runs whose completed-attempt inventories are already in R2, and needs `ALLOY_API_KEY` too.

```bash
uv run python -m robot_loop.cmd.upload_bundles runs/robot/telemetry
uv run python -m robot_loop.cmd.backfill_alloy --source sim
uv run python -m robot_loop.cmd.query "SELECT outcome, count(*) AS n FROM robot.episodes GROUP BY outcome"
```

Alastair's kit (`realarm`) runs and #37 step folders are turned into one session recording on a laptop with the keys, after the folders are copied over from the arm laptop:

```bash
uv run python -m robot_loop.cmd.import_kit FOLDER... [--attach TOUCH2.LS] --upload
```

The arm saves each run's completed-attempt inventory beside its bundles. Use `upload_bundles FOLDER --seal-complete` only for a historical folder verified to contain every attempt of its runs. R2 holds the raw bundles, Basin answers SQL over the tables, and Alloy records complete runs with their attempt IDs and helps explain why failures happen. `docs/specs/pipeline.md` and `docs/specs/query.md` hold the contracts, and the `failure-analysis` skill combines Basin and Alloy.

## Antioch

Run `uv sync`, then `uv run antioch auth login` and `uv run antioch auth switch --org org_HnzN6KJUhcYpReO2`. Run every Antioch command from this folder with `uv run antioch`. `antioch.yaml` is the team's one Antioch project, committed so that everyone runs in it; change it only in a pull request. Start your own session with `uv run antioch session new`. The skills in `.agents/skills/` cover the platform, scenario design and Isaac Sim 6, and the `antioch-research` and `antioch-jupyter` MCP servers start from `.mcp.json` and `.codex/config.toml`. `.claude/settings.json` approves the project's servers, so they start without a prompt. Use these rather than Antioch's user-level plugin. Servers are in the US and UK, so prefer `uv run antioch scenario run NAME --no-stream` and release idle sessions with `uv run antioch session release ID`.

## Data and Alloy

Every attempt is published to the `robot-loop` R2 bucket and lands in the `robot.episodes`, `robot.frames` and `robot.reviews` tables (`docs/specs/pipeline.md`). Query them with `uv run python -m robot_loop.cmd.query "<SQL>"`. Secrets come from `fnox.toml`. Alloy records complete runs with their attempt IDs and helps explain why failures happen; its MCP server, `alloy` in `.mcp.json` and `.codex/config.toml`, needs one sign-in per person (`/mcp` in Claude Code, `codex mcp login alloy` in Codex). The `failure-analysis` skill combines the two.

### Local colour sorting study

Run `PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/colour-sort/study.py runs/colour-sort` from the repo root to regenerate the four-brick fake-world comparison. The fixed protocol, policy and evidence are in `docs/research/colour-sort/`.

### Two-task teaching experiment

Run `PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/task-teaching/study.py runs/task-teaching` to train fresh sorting and reach-and-hold value tables and measure them on paired nominal and shifted trials. See `docs/research/task-teaching/protocol.md` for the task contracts and held-out metric.
