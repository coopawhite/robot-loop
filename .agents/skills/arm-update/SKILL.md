---
name: arm-update
description: Use when Alastair asks to get, pull, update or set up the robot-loop code on the arm laptop, or before any test on the real FANUC arm.
---

# Get the latest robot-loop code onto the arm laptop

Alastair runs the FANUC LR Mate and is not a software engineer, so do every step yourself, explain each in one plain sentence, and ask him only for things only he can do. Nothing in this skill moves the arm.

## First time on this laptop

1. Check the tools with `git --version` and `uv --version`. If uv is missing, install it from https://docs.astral.sh/uv/getting-started/installation/ and open a new terminal.
2. Clone the code into the home folder with `git clone https://github.com/coopawhite/robot-loop.git ~/robot-loop`. If GitHub refuses, Alastair's GitHub account needs an invite: ask him to send Cooper his GitHub username, then stop until the invite is accepted.
3. In `~/robot-loop`, run `uv sync`.
4. Ask Alastair to paste the R2 keys Cooper shared into a new file `~/robot-loop/.env`, in the shape of `.env.example`. Never print, copy or commit that file.
5. If `calibration/robot.json` is missing, follow steps 1 to 4 of `docs/workstreams/arm.md` with him before any test.

## Every time

1. In `~/robot-loop`, run `git status`. If files are changed, show him which ones and ask before going on, because pulling may need them kept.
2. Run `git switch main` and `git pull`, then `uv sync`.
3. Run `uv run pytest -q`. Every test must pass. If one fails, stop and tell him to post the failing test's name to the team.
4. Tell him the newest commit with `git log --oneline -1` and what changed since his last pull with `git log --oneline ORIG_HEAD..HEAD`, in plain words.

Then the laptop is ready for the `arm-manual-test` or `arm-loop-test` skill.
