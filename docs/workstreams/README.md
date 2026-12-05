# Workstreams

Each stream builds part of `docs/specs/stacking.md`. To start one, open Claude Code in the repo and type: `Read docs/workstreams/<stream>.md and start.`

Every stream lists the files it owns. Never edit another stream's files; open an issue with that stream's `stream:<name>` label instead, and check your own stream's issues at the start of every session. Every pull request follows "How changes land" in `AGENTS.md`: draft, ready with the `needs-review` label, a review from the orchestration agent, then a squash-merge.

At session start and before a hand-off, people and agents also read the [shared roadmap and activity dashboard](https://robot-loop-plan.cooperjwhite0.workers.dev/dashboard/) or its [JSON snapshot](https://raw.githubusercontent.com/coopawhite/robot-loop/dashboard-data/data.json). Check collection health and timestamps, then follow the source issues/PRs. Keep explicit assignees, `stream:*` labels, `blocked` labels and outcome evidence updated on GitHub; those records populate the dashboard. A merged PR is not deployment or hardware verification.

Main pushes, issue/conversation-comment updates and PR changes trigger collection, backed by a five-minute schedule. If the snapshot is stale, check the [workflow](https://github.com/coopawhite/robot-loop/actions/workflows/dashboard.yml) before using `gh workflow run dashboard.yml`; avoid duplicating an active run and verify the published `last_success` advances.

Requests within five minutes of the last attempt reuse the same snapshot. A successful skipped workflow does not clear an earlier collection error or advance its timestamps.

The dashboard also runs locally without Cloudflare: fetch with `git fetch origin +refs/heads/dashboard-data:refs/remotes/origin/dashboard-data`, run `python3 site/dashboard.py local`, and open `http://127.0.0.1:8765/`. Each subsequent fetch of that ref updates the running page within fifteen seconds. Normal clones include it in `git fetch origin`; single-branch clones need the explicit command. Offline data retains its published timestamps.

| Stream | Owner | Brief | Waits on |
|---|---|---|---|
| Arm | Alastair | `arm.md` | Nothing |
| Cell | Cooper, with the `blocks` session | `cell.md` | The CAD files |
| Stack task | open | `stack.md` | Nothing |
| Perception | open | `perception.md` | The cell stream's loaders, and test pictures from the real cameras |
| Sim | Paul, with Cooper approving Antioch | `sim.md` | Nothing; the measured cell and the CAD are in `vendor/lr_mate_starter/event_2026-12-05/` |
| Learning and data | Micah | `learning.md` | The stack contract, then rows from the first runs |
| Pitch | Cooper and Paul | `pitch.md` | A baseline on the arm |

The stack stream lands the contract in `docs/specs/stacking.md` first, within 45 minutes. Everyone else builds against it.
