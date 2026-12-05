# Query layer

Two stores describe the same attempts, and the improvement agents read both. The Cloudflare tables answer how often something happens. Alloy answers why. They share one key, `episode_id`, which every bundle carries.

```text
attempt ─┬─▶ R2 raw/ ─▶ Worker and Workers AI ─▶ robot.episodes, robot.frames, robot.reviews ─┐
         │                                                                                    ├─▶ agents and people
         └─▶ Alloy Storage ─▶ Scenarios and release comparisons ──────────────────────────────┘
```

## The tables

- `robot_loop/cmd/query.py "<SQL>"` runs one read-only Basin SQL query and prints the rows, or JSON with `--json`.
- `robot_loop/ports.py` and `robot_loop/adapters/bundles.py` and `robot_loop/adapters/basin.py` give the trainer and `robot_loop/cmd/report.py` typed episodes and reviews from Basin, from raw bundles in R2, or from a local folder.
- Relabels append rows, so every query takes the newest row per `episode_id`.

## Alloy

- Each attempt is pushed to Alloy Storage at path `robot-loop/<episode_id>` (`episode.mcap` and `metadata.json`) when `ALLOY_API_KEY` is set. The SDK stores that path under `uploads/sdk-uploads/`. The key is created under Data → API keys. Uploads go to `https://data.usealloy.ai`, or to `ALLOY_DATA_URL` when that is set. A repeated upload leaves a complete recording in place.
- Agents reach Alloy through its MCP server, which signs in through the browser. Each person connects it once in their own Claude Code or Codex.
- Alloy Scenarios hold the failure modes the team has confirmed, so Alloy flags them on every new attempt. Its release comparisons check one policy version against another.

## How a question is answered

The `failure-analysis` skill in `.agents/skills/` is the recipe. Count the failure modes in the tables, take the episode ids of the biggest one, ask Alloy for the root cause with those ids, and propose one change. After the change ships, the same query shows whether the count fell, and Alloy's comparison confirms it.

## The reliability page

`robot_loop/cmd/report.py --json` writes `site/public/reliability.json` from the same reader as the printed summary. `site/public/reliability.html` reads that file. The page does not query the tables, and it has no keys. Run the command again after a batch, then deploy the site with `site/deploy.sh`.

The stack rate per policy version and the step success per level are `site/public/stack-chart.png`. `report --from r2 --chart site/public/stack-chart.png` writes that file, and `--since TIME` limits it to recent attempts. The page embeds the file.

The snapshot is the newest row per attempt:

- Stack rate is the share of stack runs whose top level was placed, per source and policy version. A run is the steps that share a `stack_id`. The page shows this on the chart, not as a second drawing.
- Step success per level is on the same chart. The snapshot's kind totals count every attempt of that brick kind, including ones that are not stack steps.
- Pick and place success is per source and version, with the attempt count. A pick is an attempt whose outcome is `placed`, `dropped` or `not_seated`. A place is an attempt whose outcome is `placed`.
- Failure outcomes and labelled causes are counted per source and version. Workers AI suggestions come from `robot.reviews`, joined on `episode_id`.
- The trend is the placed share of each batch, in time order. Attempts with an empty `batch_id` stay in the totals and off the trend.
- Pick error is the mean distance in millimetres from the pose the cameras reported to the true pose, where `truth` records one. Two bricks of one kind use the nearer true pose.

## Checks

- `robot_loop/cmd/query.py` returns rows for `SELECT count(*) FROM robot.episodes`.
- `report --json` writes `site/public/reliability.json`, and the reliability page reads that file.
- An episode id taken from `robot.episodes` can be found in Alloy.
