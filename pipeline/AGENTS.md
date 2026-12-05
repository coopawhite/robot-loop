# pipeline/

The Cloudflare Worker that turns bundles in R2 into rows in the Iceberg tables, and the table schemas.

- `src/rows.ts` is pure shaping: bundle in, rows and the review prompt out. Every change here gets a test in `test/rows.test.ts`.
- `src/index.ts` is the queue handler: it reads from R2, calls Workers AI, and sends rows to the streams.
- `schemas/*.json` are the stream schemas. Streams can't change in place, so after editing one, run `scripts/cloudflare/setup.sh streams`, put the new stream ids into `wrangler.jsonc`, deploy, and run `replay_raw`.

## Commands

Run these from `pipeline/` after `pnpm install`:

```bash
pnpm test
pnpm check
pnpm exec wrangler deploy
```

`scripts/cloudflare/setup.sh all` builds the Cloudflare side from nothing. `setup.sh sinks` drops the four `robot.*` tables and recreates the sinks and pipelines, which make the tables again, because a catalog sink can't write to a table that exists. `setup.sh streams` recreates the streams and then does the same. After either, deploy the Worker and rebuild the rows from R2:

```bash
uv run --env-file .env python -m robot_loop.cmd.replay_raw
uv run --env-file .env python -m robot_loop.cmd.query "SELECT source, count(DISTINCT episode_id) AS n FROM robot.episodes GROUP BY source"
```

The distinct episodes per source should match the episode manifests under R2 `raw/<source>/`. The script reads `R2_ACCOUNT_ID` and `WRANGLER_BASIN_SQL_AUTH_TOKEN` from `.env`, and runs Wrangler as whoever is signed in. Deploying needs Workers Scripts: Edit and Queues: Edit, and the rest needs Pipelines: Edit, Workers R2 Data Catalog: Edit and Workers R2 Storage: Edit, on the robot-loop account.

## Rules

- Use `pnpm` only. Run `pnpm test` and `pnpm check` before every change.
- Run Wrangler commands that create resources from this folder or through `scripts/cloudflare/setup.sh`, because Wrangler reads `wrangler.jsonc` from the current folder.
- Tables are append-only. Add a column by adding a field to the schema, and readers must cope with rows that lack it.
