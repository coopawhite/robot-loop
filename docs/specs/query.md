# Query layer

Two stores describe the same attempts, and the improvement agents read both. The Cloudflare tables answer how often something happens. Alloy answers why. They share one key, `episode_id`, which every bundle carries.

```text
R2 raw/ ─┬─▶ Worker and Workers AI ─▶ robot.episodes, robot.frames, robot.reviews ─┐
         │                                                                        ├─▶ agents and people
         └─▶ Alloy import ─▶ Alloy's own store, Scenarios and release comparisons ─┘
```

## The tables

- `robot_loop/cmd/query.py "<SQL>"` runs one read-only Basin SQL query and prints the rows, or JSON with `--json`.
- `robot_loop/ports.py` and `robot_loop/adapters/bundles.py` and `robot_loop/adapters/basin.py` give the trainer and `robot_loop/cmd/report.py` typed episodes and reviews from Basin, from raw bundles in R2, or from a local folder.
- Relabels append rows, so every query takes the newest row per `episode_id`.

## Alloy

- Each attempt is pushed to Alloy Storage as `robot-loop/<episode_id>/episode.mcap` and `metadata.json` when `ALLOY_API_KEY` is set. The key is created under Data → API keys. `ALLOY_DATA_URL` defaults to `https://data.usealloy.ai` inside the SDK.
- Agents reach Alloy through its MCP server, which signs in through the browser. Each person connects it once in their own Claude Code or Codex.
- Alloy Scenarios hold the failure modes the team has confirmed, so Alloy flags them on every new attempt. Its release comparisons check one policy version against another.

## How a question is answered

The `failure-analysis` skill in `.agents/skills/` is the recipe. Count the failure modes in the tables, take the episode ids of the biggest one, ask Alloy for the root cause with those ids, and propose one change. After the change ships, the same query shows whether the count fell, and Alloy's comparison confirms it.

## Checks

- `robot_loop/cmd/query.py` returns rows for `SELECT count(*) FROM robot.episodes`.
- An episode id taken from `robot.episodes` can be found in Alloy.
