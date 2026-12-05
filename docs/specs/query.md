# Query layer

Two stores describe the same attempts, and the improvement agents read both. The Cloudflare tables answer how often something happens. Alloy answers why. They share one key, `episode_id`, which every bundle carries.

```text
attempt ─┬─▶ R2 raw/ ─▶ Worker and Workers AI ─▶ robot.episodes, robot.frames, robot.reviews ─┐
         │                                                                                    ├─▶ agents and people
         └─▶ Alloy Storage ─▶ Scenarios and release comparisons ──────────────────────────────┘
```

## The tables

- `robot_loop/cmd/query.py "<SQL>"` runs one read-only Basin SQL query and prints the rows, or JSON with `--json`.
- `robot_loop/ports.py` and `robot_loop/adapters/bundles.py` and `robot_loop/adapters/basin.py` give the trainer and `robot_loop/cmd/report.py` typed episodes and reviews from Basin, from raw bundles in R2, from a local folder of bundles, or from the dated rows files a run keeps (`local.RowReader`).
- Relabels append rows, so every query takes the newest row per `episode_id`.

## Alloy

- Each completed batch is pushed to Alloy as one `run.mcap` with a `metadata.json` sidecar when `ALLOY_API_KEY` is set. Filter missions by `batch_id`, then find the requested `episode_id` on the `/run/attempt` topic. Historical per-attempt missions can still be found by their episode metadata. Uploads use `ALLOY_DATA_URL` or `https://data.usealloy.ai` and reuse an existing complete recording.
- Agents reach Alloy through its MCP server, which signs in through the browser. Each person connects it once in their own Claude Code or Codex.
- Alloy Scenarios hold the failure modes the team has confirmed, so Alloy flags them in newly uploaded recordings. Its release comparisons check one policy version against another.

## How a question is answered

The `failure-analysis` skill in `.agents/skills/` is the recipe. Count the failure modes in the tables, take the episode ids of the biggest one, ask Alloy for the root cause with those ids, and propose one change. After the change ships, the same query shows whether the count fell, and Alloy's comparison confirms it.

`robot_loop/cmd/triage.py` runs the same recipe with an OpenAI model in place of a person: it clusters the failures from the tables, asks the model for root causes and a testable fix, A/B tests a policy fix in the sim, and opens a draft pull request or comments on #104.

## Checks

- `robot_loop/cmd/query.py` returns rows for `SELECT count(*) FROM robot.episodes`.
- An episode id taken from `robot.episodes` can be found in Alloy.
