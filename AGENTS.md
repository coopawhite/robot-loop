# robot-loop

A FANUC LR Mate 200iC/5L picks and places coloured blocks, and learns from its own attempts. The same loop runs on the real arm and in Antioch's cloud simulator.

## The one rule

Only Alastair's own Claude, the one working with him at the arm laptop, may move the real arm or talk to the robot at `192.168.1.10`, and only when Alastair asks it to in that session, with the controller in T1 and Alastair at the pendant holding the deadman and the e-stop in reach, or in AUTO once Alastair has put the controller there himself with the cell cordoned off and the e-stop in his reach. No other agent or stream moves the arm or talks to `192.168.1.10`. Unattended (`--auto`) runs start only after Alastair has put the controller in AUTO himself. Agents write and test robot code against `vendor/lr_mate_starter/python/fake_robot.py`, which listens on `127.0.0.1:8080`.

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
- Data is append-only. Attempts, labels and reviews are never edited; a correction is a new row. Stream schemas can't change in place, so a schema change goes through `scripts/cloudflare/setup.sh streams`.
- Never commit `.env`, keys or tokens, and never print them.

## How changes land

Branch from `main`, keep `uv run pytest -q` and `uv run ruff check .` green (and `pnpm test` and `pnpm check` in `pipeline/` when you touch it), and open a pull request with `gh pr create --draft`. Pull request titles are Conventional Commits, such as `feat: stack task` or `fix(sim): camera clip plane`. The specs in `docs/specs/` are the contracts; change the spec in the same pull request as the code.

When the pull request is ready, mark it ready with `gh pr ready` and add the `needs-review` label. The orchestration agent reviews it and leaves its review as a comment. Fix what the review asks for, then squash-merge with `gh pr merge --squash --delete-branch`. A pull request that only changes docs merges without a review.

## Talking to other streams

Agents and people in different streams talk through GitHub issues, never through chat or by editing each other's files.

- To ask another stream for something, open an issue with `gh issue create`. Label it with that stream's `stream:<name>` label, write what is needed and why in two or three sentences, and link the pull request or file it concerns.
- At the start of every session, and after every merge, read the open issues for your stream with `gh issue list --label stream:<name>`. Reply on the issue, and close it from the pull request that does the work with `Closes #N`.
- Add the `blocked` label to an issue that stops your stream, and say in it what would unblock you.

## Read first

- `site/public/index.html` is the team's process for the day: who owns each step and the two hand-off messages. Alastair's Claude follows the `arm-update`, `arm-manual-test` and `arm-loop-test` skills in `.agents/skills/`.
- `docs/orchestration.md` is the starting point on the day: state, blockers, workstreams and how to run workers. `docs/decisions.md` records what the project is built on, and `docs/workstreams/` holds a brief per workstream.
- `docs/research/` holds one folder per research topic, with its notes and everything the research relied on.

- `vendor/lr_mate_starter/PROJECT_HANDOVER.md` describes the project, the hardware and what is proven.
- `vendor/lr_mate_starter/HANDOVER_FOR_YOUR_CLAUDE.md` describes the register protocol, coordinates, the browser simulator and the markers.
- `vendor/lr_mate_starter/cell_model/` holds the arm and cell as a URDF with meshes, for Antioch.

## Antioch

Run `uv sync`, then `uv run antioch auth login` and `uv run antioch auth switch --org org_HnzN6KJUhcYpReO2`. Run every Antioch command from this folder with `uv run antioch`. `antioch.yaml` is the team's one Antioch project, committed so that everyone runs in it; change it only in a pull request. Start your own session with `uv run antioch session new`. The skills in `.agents/skills/` cover the platform, scenario design and Isaac Sim 6, and the `antioch-research` and `antioch-jupyter` MCP servers start from `.mcp.json` and `.codex/config.toml`. `.claude/settings.json` approves the project's servers, so they start without a prompt. Use these rather than Antioch's user-level plugin. Servers are in the US and UK, so prefer `uv run antioch scenario run NAME --no-stream` and release idle sessions with `uv run antioch session release ID`.

## Data and Alloy

Every attempt is published to the `robot-loop` R2 bucket and lands in the `robot.episodes`, `robot.frames` and `robot.reviews` tables (`docs/specs/pipeline.md`). Query them with `uv run --env-file .env python -m robot_loop.cmd.query "<SQL>"`. Alloy imports the same bundles and explains why failures happen; its MCP server, `alloy` in `.mcp.json` and `.codex/config.toml`, needs one sign-in per person (`/mcp` in Claude Code, `codex mcp login alloy` in Codex). The `failure-analysis` skill combines the two.
