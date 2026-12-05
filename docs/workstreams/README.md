# Workstreams

Each stream builds part of `docs/specs/stacking.md`. To start one, open Claude Code in the repo and type: `Read docs/workstreams/<stream>.md and start.`

Every stream lists the files it owns. Never edit another stream's files; send its owner a message in the team chat instead. Every pull request is opened with `gh pr create --draft`, then marked ready and squash-merged, and its title is a Conventional Commit.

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
