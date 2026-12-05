# pipeline/

The Cloudflare Worker that turns bundles in R2 into rows in the Iceberg tables, and the table schemas.

- `src/rows.ts` is pure shaping: bundle in, rows and the review prompt out. Every change here gets a test in `test/rows.test.ts`.
- `src/index.ts` is the queue handler: it reads from R2, calls Workers AI, and sends rows to the streams.
- `schemas/*.json` are the stream schemas. Streams can't change in place, so after editing one, run `scripts/cloudflare/setup.sh streams --drop-tables`, put the new stream ids into `wrangler.jsonc`, deploy, and run `replay_raw`.

## Commands

Run these from `pipeline/` after `pnpm install`:

```bash
pnpm test
pnpm check
pnpm exec wrangler deploy
```

`scripts/cloudflare/setup.sh all` builds the Cloudflare side from nothing, `setup.sh sinks` recreates the sinks and pipelines, and `setup.sh streams` recreates the streams and then the sinks. A catalog sink makes its table and can't write to one that exists, so each stops while a `robot.*` table exists. Given `--drop-tables`, it purges all four tables first:

```bash
scripts/cloudflare/setup.sh sinks --drop-tables
```

R2 `raw/` is the source of truth, and `replay_raw` rebuilds every table from it. After a drop, deploy the Worker, then rebuild and check the rows:

```bash
uv run python -m robot_loop.cmd.replay_raw
uv run python -m robot_loop.cmd.query "SELECT source, count(DISTINCT episode_id) AS n FROM robot.episodes GROUP BY source"
```

The distinct episodes per source should match the episode manifests under R2 `raw/<source>/`, leaving out the `labels/` manifests. The script reads `R2_ACCOUNT_ID` and `WRANGLER_BASIN_SQL_AUTH_TOKEN` through fnox, and runs Wrangler as whoever is signed in. Deploying needs Workers Scripts: Edit and Queues: Edit, and the rest needs Pipelines: Edit, Workers R2 Data Catalog: Edit and Workers R2 Storage: Edit, on the robot-loop account.

`sync_sim` sends sim bundles to Alloy as well as R2 when `ALLOY_API_KEY` is set. To push the attempts already in R2 to Alloy, someone whose key decrypts `ALLOY_API_KEY` in `fnox.toml` runs the dry run, checks that it reports no failures, and then runs the backfill. Alloy can't overwrite a recording, so the dry run comes first:

```bash
uv run python -m robot_loop.cmd.backfill_alloy --source sim --dry-run
uv run python -m robot_loop.cmd.backfill_alloy --source sim
```

## Rules

- Use `pnpm` only. Run `pnpm test` and `pnpm check` before every change.
- Run Wrangler commands that create resources from this folder or through `scripts/cloudflare/setup.sh`, because Wrangler reads `wrangler.jsonc` from the current folder.
- Tables are append-only. Add a column by adding a field to the schema, and readers must cope with rows that lack it.
