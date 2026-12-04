---
name: robot-triage
description: Use when asked to watch for real robot runs, triage manual or physical attempts, or explain why real picks failed in robot-loop.
---

# Robot triage

Watch for new real attempts, label why each failure happened, and recommend one change per batch. The contract is `docs/specs/agents.md`; the cause list is in `docs/specs/episode-log.md`.

Run these from the repo root. Every command that reads attempts takes `--from basin` (the tables, the default), `--from r2` (the raw bundles) or `--from local --root DIR`. Use `--from r2` while Basin SQL is unavailable; it has no model reviews, so `robot_loop.cmd.report` omits that line.

Loop every few minutes:

1. Find your last report: the newest file in `runs/robot/triage/`, whose name is the batch's start time. Run `uv run python -m robot_loop.cmd.report --since THAT_TIME`; the `robot` rows are the new real attempts. If there are none, wait.
2. Count the batch's failure modes and ask Alloy for the root cause of the biggest one, as the `failure-analysis` skill describes. For each failed attempt, also read its row in `robot.episodes`, its row in `robot.reviews`, its pictures under its `raw_prefix` in R2, and the operator's note. With Basin SQL: `pnpm exec wrangler basin sql query ${R2_ACCOUNT_ID}_robot-loop "SELECT * FROM robot.reviews WHERE episode_id = 'ID'"`, run from `pipeline/` after `pnpm install`. Without it, read `raw/robot/DATE/ID/episode.json` and `images/` from R2.
3. Where the evidence points to a different cause from the cause list, run `uv run python -m robot_loop.cmd.relabel ID CAUSE --by triage-agent --note "WHY"`. It publishes a new bundle with the same id, the current time and `labelled_by: triage-agent`, and refuses an attempt the operator labelled.
4. Write `runs/robot/triage/BATCH.md` with: the batch's success rate and policy version, the causes counted, the pattern across failures with the ids that show it, and one recommended change naming the file it would touch.
5. Commit on a branch named `triage/BATCH` and open a draft pull request. Include the recommended change only if it is in `robot_loop/` or `sim/`.
6. Put the output of `uv run python -m robot_loop.cmd.report --since THAT_TIME` in the pull request body.

Never move the arm, never merge, and never edit `robot_loop/adapters/robot/` without a person asking.
