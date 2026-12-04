# Learning and triage

Repo `coopawhite/robot-loop`. Read `AGENTS.md`, `docs/decisions.md`, `docs/specs/agents.md`, `docs/specs/query.md` and the `robot-triage` and `failure-analysis` skills.

## Goal

After every real batch, a candidate policy is trained from the tables and the triage report says which failure mode to fix next and how.

## Steps

1. Run the `robot-triage` loop: after each new real batch, follow `failure-analysis`, write `runs/robot/triage/<batch>.md`, and open a pull request with any recommended change to `robot_loop/` or `sim/`.
2. After each real batch, run `uv run --env-file .env python -m robot_loop.cmd.train --from basin`, then `robot_loop.cmd.report --from basin`, and open a pull request with the new policy file and the report.
3. Promote a version to the arm only when it beats the current one on the five test setups. Tell Alastair which file to run.
4. If time allows, add a success predictor: a small model of success probability before an attempt, used to weight attempts by how much better or worse than predicted they went.

## Owns

`policies/`, `runs/robot/triage/`, `robot_loop/domain/learn.py` (with the task workstream), `robot_loop/cmd/train.py`, `robot_loop/cmd/report.py`, `.agents/skills/robot-triage/`. Open a pull request for each change, mark it ready and squash-merge it.

## Report

Success per policy version on the test setups, and the failure mode each version targeted.
