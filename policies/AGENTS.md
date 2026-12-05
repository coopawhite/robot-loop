# policies/

The policy files that the arm, the pretend arm and the sim run: one `vN.json` per version, and a `vN.pt` beside it for a network policy.

## Rules

- Versions are one series, `v0`, `v1`, `v2` and so on, whichever command trained them. A new policy takes the next free number when its pull request opens, so check `ls policies` on `main` and `gh pr list` first, and keep that number when the pull request merges.
- Each policy's `trained_on` names its source: `local:sim=593` for 593 attempts from sim bundles, `local:sim/real=163` for attempts from `camera=real` sim batches, `antioch:RUN_ID` for a network policy trained by `rl_train`, and an empty list for `v0`, which trusts the cameras exactly.
- The real arm runs `v0`, or a version trained only on real attempts, and never a version trained on sim attempts. The sim's camera errors, 5 to 12 mm, are much larger than the real arm's 1 to 2 mm, so a sim-trained correction moves the real arm off its target (issue #54).
- Policy files are append-only. A retrained policy is a new version, and an existing file is never edited.
- `uv run python -m robot_loop.cmd.train` writes the next table policy, and `rl_train` writes a network policy and its `.pt` file; the root's "Running the loops" and `sim/AGENTS.md` give the commands.

Experimental Q tables live under the gitignored `candidates/teaching/<task>/<sha256>.json`. The SHA-256 identifies an immutable task-scoped revision with a parent and generation. Only released policies consume a top-level global vN. Candidate lineage, held-out evaluation and statistical gate output are research evidence. The teaching command produces no deployable arm policy.
