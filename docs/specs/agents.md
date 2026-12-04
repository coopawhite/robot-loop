# Agents

Two agents run all day on a laptop with the repo checked out, each following a skill in `.agents/skills/`. Neither moves the real arm, merges to `main` or promotes a policy; each proposes, and a person approves.

## Simulation keeper (`sim-keeper`)

Keeps the one Antioch session busy and turns finished runs into data.

Every few minutes it:

1. Checks `uv run antioch scenario list`. If nothing is running or queued, it submits the next `lrmate_batch` with the newest candidate policy.
2. For a run that errored, reads `uv run antioch scenario logs <run>`, fixes the scenario if the cause is clear and small, and otherwise reports it in the team channel with the run link.
3. For a run that passed, waits for its attempts to appear in `robot.episodes`, then runs `robot_loop/cmd/train.py` to write the next candidate policy from the tables and opens a draft pull request with it.
4. Releases the session when the queue is empty for 15 minutes.

## Robot triage (`robot-triage`)

Listens for new real attempts and explains them.

Every few minutes it:

1. Queries `robot.episodes` for real attempts newer than its last triage report. A new batch starts a triage.
2. Follows the `failure-analysis` skill: counts the batch's failure modes in the tables, then asks Alloy for the root cause of the biggest one, with its episode ids. For each failed attempt it also reads the Workers AI review in `robot.reviews`, the pictures in R2, the moves and the operator's note. Where it agrees with neither the judge nor the review, it publishes a relabel with `labelled_by: triage-agent`.
3. Writes `runs/robot/triage/<batch>.md`: success for the batch, the causes counted, the pattern it sees (for example, "every miss on the left half of the sheet is short in X"), and one recommended change, saying which file it would change.
4. Opens a draft pull request with the report and, if it recommends a change to `robot_loop/` or the simulation's randomisation, that change too.

## Checks

- Neither agent's commits touch `robot_loop/adapters/robot/` without a person's review.
- Every draft pull request names the runs it was built from.
