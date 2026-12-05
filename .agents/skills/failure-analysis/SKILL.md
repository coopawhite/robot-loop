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

First verify that the requested episode IDs reached Alloy; R2 presence or MCP sign-in alone does not prove delivery or ingestion. `docs/alloy-outcomes.md` gives the delivery checks and evidence table. `sync_sim RUN_ID --require-alloy` supports batch and multi-policy RL archives and fails when either store rejects a bundle.

Ask Alloy through its MCP tools when connected: name the failure mode, exact episode IDs, policy versions, report IDs and missing evidence, and ask for the root cause and the evidence. Read report bodies and preserve measured-versus-predicted distinctions and coverage limits. Use its Scenarios to watch for a confirmed failure mode, and its release comparison to check one policy version against another.

If Alloy's tools are not connected, say so and continue from the tables, the reviews and the pictures under each row's `raw_prefix`.

## The answer

State the failure mode, how often it happens and since when, the evidence from Alloy or the pictures with episode ids, and one change that would address it, naming the file it touches.

Keep complete towers / started towers separate from placed steps / attempted steps at each level. Level rates are conditional on reaching the level and include retries; do not multiply them into a tower rate. Compare matched camera models and seeds, and retain unavailable recordings and unverified hypotheses in the answer.
