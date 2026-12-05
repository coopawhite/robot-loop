# Workstreams

Each stream builds part of `docs/specs/stacking.md`. To start one, open Claude Code in the repo and type: `Read docs/workstreams/<stream>.md and start.`

Every stream lists the files it owns. Never edit another stream's files; open an issue with that stream's `stream:<name>` label instead, and check your own stream's issues at the start of every session. Every pull request follows "How changes land" in `AGENTS.md`: draft, ready with the `needs-review` label, a review from the orchestration agent, then a squash-merge.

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
