---
name: failure-analysis
description: Use when asked which failures keep happening on the robot or in simulation, why they happen, or whether a policy version fixed them, in robot-loop. Combines SQL over the Cloudflare tables with Alloy's investigation.
---

# Failure analysis

Answer "how often" with SQL over the Cloudflare tables, and "why" with Alloy. Join the two on `episode_id`, which every bundle carries in `episode.json` and `manifest.json`. The contract is `docs/specs/query.md`.

## How often: the tables

Run read-only SQL with `uv run python -m robot_loop.cmd.query "<SQL>"`. Basin SQL has no UNNEST. Take the newest row per `episode_id`, because relabels append rows.

```sql
-- the newest label per attempt, used by every query below
WITH latest AS (
  SELECT * FROM robot.labels
  QUALIFY row_number() OVER (PARTITION BY episode_id ORDER BY labelled_at DESC) = 1
)
-- success per source and policy version
SELECT e.source, e.policy_version, count(*) AS attempts, avg(l.reward) AS placed
FROM robot.episodes e JOIN latest l ON l.episode_id = e.episode_id
GROUP BY e.source, e.policy_version ORDER BY e.source, e.policy_version;

-- the most common failure causes since a time, with the AI's suggestion where nobody labelled a cause
WITH latest AS (SELECT * FROM robot.labels QUALIFY row_number() OVER (PARTITION BY episode_id ORDER BY labelled_at DESC) = 1)
SELECT e.block_kind, coalesce(l.cause, r.suggested_cause) AS cause, count(*) AS n
FROM robot.episodes e JOIN latest l ON l.episode_id = e.episode_id
LEFT JOIN robot.reviews r ON r.episode_id = e.episode_id
WHERE l.reward = 0 AND e.started_at >= TIMESTAMP '2026-12-05 00:00:00'
GROUP BY e.block_kind, coalesce(l.cause, r.suggested_cause) ORDER BY n DESC LIMIT 10;

-- success per batch
WITH latest AS (SELECT * FROM robot.labels QUALIFY row_number() OVER (PARTITION BY episode_id ORDER BY labelled_at DESC) = 1)
SELECT e.batch_id, e.policy_version, count(*) AS attempts, avg(l.reward) AS placed
FROM robot.episodes e JOIN latest l ON l.episode_id = e.episode_id
GROUP BY e.batch_id, e.policy_version ORDER BY e.batch_id;
```

## Why: Alloy

Alloy receives one MCAP per completed batch. Use the `batch_id` from Basin to find the mission and the `episode_id` on `/run/attempt` to find the failed step. Older attempt missions carry the episode ID in their mission metadata. When the MCP tools are connected, ask Alloy for the root cause and supporting observations with those IDs and policy versions. Use its Scenarios to watch for a failure mode you have confirmed, and its release comparison to check one policy version against another.

If Alloy's tools are not connected, say so and continue from the tables, the reviews and the pictures under each row's `raw_prefix`.

## The answer

State the failure mode, how often it happens and since when, the evidence from Alloy or the pictures with episode ids, and one change that would address it, naming the file it touches.
