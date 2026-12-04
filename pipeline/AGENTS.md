# pipeline/

The Cloudflare Worker that turns bundles in R2 into rows in the Iceberg tables, and the table schemas.

- `src/rows.ts` is pure shaping: bundle in, rows and the review prompt out. Every change here gets a test in `test/rows.test.ts`.
- `src/index.ts` is the queue handler: it reads from R2, calls Workers AI, and sends rows to the streams.
- `schemas/*.json` are the stream schemas. Streams can't change in place, so after editing one, run `scripts/cloudflare/setup.sh streams`, put the new stream ids into `wrangler.jsonc`, and deploy.

## Rules

- Use `pnpm` only. Run `pnpm test` and `pnpm check` before every change, and deploy with `pnpm exec wrangler deploy` from this folder.
- Run Wrangler commands that create resources from this folder or through `scripts/cloudflare/setup.sh`, because Wrangler reads `wrangler.jsonc` from the current folder.
- Tables are append-only. Add a column by adding a field to the schema, and readers must cope with rows that lack it.
