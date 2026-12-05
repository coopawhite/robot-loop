# Orchestration guide for Saturday 5 December

This is the lead agent's starting point on the day. It says what exists, what is blocked, who owns which workstream, and how to run workers. Read it with `AGENTS.md`, `docs/decisions.md` and the specs in `docs/specs/`.

The event runs in Sydney: kick-off 10:00, submissions close at 18:30, pitches from 19:15. The team is Cooper, Alastair (who owns and runs the arm), Micah, Paul, and the collaborators `youngm104` and `Hommus`. The plan page is at https://robot-loop-plan.cooperjwhite0.workers.dev.

## What exists

Start each coordination pass with the [shared roadmap and activity dashboard](https://robot-loop-plan.cooperjwhite0.workers.dev/dashboard/) or its [JSON snapshot](https://raw.githubusercontent.com/coopawhite/robot-loop/dashboard-data/data.json), then read the linked stream issues. Check `health` and `last_success` before relying on it. All agents should do the same at session start and before hand-offs; assignments, blockers and evidence are maintained on GitHub, not in a separate local dashboard.

| Piece | State | Where |
|---|---|---|
| Attempt loop, policy, judge, learner, labels | Working, with 86 tests including the layer check | `robot_loop/domain/`, `robot_loop/application/` |
| Pretend arm | Working; learns a hidden 6 mm camera error from 70% to 100% in three versions | `robot_loop/adapters/fake/`, `robot_loop/cmd/run_fake.py` |
| Real arm adapter | Built and tested only against the pretend controller; needs calibration on the day | `robot_loop/adapters/robot/`, `robot_loop/cmd/run_robot.py` |
| Unattended runs | Built; self-resetting, with pauses for a human reset and a `STOP` file | `robot_loop/cmd/run_robot.py --auto` |
| Fanuc in Antioch | Model check, straight-line moves, pick and place and 200-attempt batches all pass | `sim/`, `robot_loop/adapters/isaac/` |
| Telemetry bundles | Each attempt publishes its row, an MCAP recording, pictures and a manifest to R2 | `robot_loop/domain/bundle.py`, `robot_loop/adapters/r2.py` |
| Cloudflare Worker | Deployed; turns each bundle into episode, frame and label rows and a Workers AI review | `pipeline/` |
| Cloudflare tables | Filling: the simulated and pretend-arm attempts in R2 are in `robot.episodes`, and failed ones have reviews | `scripts/cloudflare/setup.sh` |
| Query layer | Working: `query`, `report` and `train` read the tables through Basin SQL | `robot_loop/cmd/query.py`, `robot_loop/adapters/bundles.py` and `robot_loop/adapters/basin.py` |
| Alloy | Its MCP server is in `.mcp.json` and needs one sign-in per person; the bucket import of `raw/` is not connected | `docs/specs/query.md` |
| Agent skills | `failure-analysis`, `robot-triage`, `sim-keeper`, plus Antioch's skills | `.agents/skills/` |

## Blockers to clear first

1. **The measurements form.** https://robot-loop-plan.cooperjwhite0.workers.dev/measure collects the controller, sheet, stack spot, camera, block and rules facts. `calibration/robot.json` is written from it.
2. **The organisers' rules.** Whether blocks start upright, the stack order, and how a stack is scored.
3. **Alloy.** Connect its bucket import to `raw/` in `robot-loop` with an R2 key that can only read that bucket. Each person signs in to the `alloy` MCP server once. Ask the Alloy team at kick-off how bundles become missions.

## Workstreams

Each workstream has a brief in `docs/workstreams/` that can be passed straight to a worker. Two workers never edit the same files; each brief says what it owns.

The task is `docs/specs/stacking.md`, and `docs/workstreams/README.md` lists the streams, their owners, their briefs and what each one waits on. The stack stream lands the contract first, and the other streams build against it. The critical path is the contract, then the fake arm stacking, then one attended stack on the real arm, then versions that beat its stack rate.

## Running workers

The lead runs in Rex and spawns each worker with the `general-tools:spawn-session` skill, in its own worktree at `~/projects/robot-loop-wt-<name>` cut from `origin/main`. Secrets come from `fnox.toml` in the worktree. Never commit `.env`. A worker opens a pull request, marks it ready and squash-merges it, then reports with the pull request URL and closes. The lead confirms each merge on `main` with the tests before telling anyone it landed.

## Rules for every agent

- Only Alastair's own Claude at the arm laptop may start runs on the real arm or read the controller at `192.168.1.10`, when Alastair asks it to in that session, in T1 with him at the pendant holding the deadman and the e-stop in reach. No other agent moves the arm or talks to `192.168.1.10`, and Alastair starts unattended runs himself.
- Ask Cooper before any Antioch session or scenario run. Antioch runs under his login, the organisers watch usage, and the account has one session at a time.
- Data is append-only. Attempts, labels and reviews are never edited.
- Secrets live in `fnox.toml` and are never printed. An optional `.env` is never committed. Antioch's secrets are shared with every team, so R2 keys never go there.

## Resources

| Resource | Value |
|---|---|
| Repo | https://github.com/coopawhite/robot-loop |
| R2 bucket | `robot-loop`; attempts under `raw/<source>/<date>/<episode_id>/` |
| Basin warehouse | `<R2_ACCOUNT_ID>_robot-loop`; tables `robot.episodes`, `robot.frames`, `robot.labels`, `robot.reviews` |
| Streams | `robot_episodes_stream`, `robot_frames_stream`, `robot_labels_stream`, `robot_reviews_stream`, with ids in `pipeline/wrangler.jsonc` |
| Queue | `robot-loop-episodes`, with dead letters in `robot-loop-episodes-dlq`; fed by an R2 notification on `raw/**/manifest.json` |
| Worker | `robot-loop-pipeline`; watch it with `pnpm --dir pipeline exec wrangler tail robot-loop-pipeline` |
| Team site | https://robot-loop-plan.cooperjwhite0.workers.dev: the process, onboarding and the plan, from `site/`; deploy with `site/deploy.sh` |
| Antioch | Organisation `org_HnzN6KJUhcYpReO2`; the team's project is in the committed `antioch.yaml` |
| Robot link | Controller 192.168.1.10, laptop 192.168.1.20, direct Ethernet; internet by phone tether |
