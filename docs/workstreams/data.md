# Data pipeline and Alloy

Repo `coopawhite/robot-loop`. Read `AGENTS.md`, `docs/orchestration.md`, `docs/specs/pipeline.md`, `docs/specs/query.md` and `pipeline/AGENTS.md`.

## Goal

Every published attempt reaches the Cloudflare tables within two minutes, `robot_loop/cmd/query.py` returns real rows, and Alloy reads the same bundles.

## Steps

1. Check that `pnpm --dir pipeline exec wrangler basin pipelines list` shows all four pipelines running, and that `uv run --env-file .env python -m robot_loop.cmd.report` prints rows for each source in R2.
2. Run every query in `.agents/skills/failure-analysis/SKILL.md` and fix any that Basin SQL rejects.
3. Check one failed attempt has a row in `robot.reviews`. If the vision model refuses with a licence message, the Worker sends "agree" once; confirm that worked.
4. Connect Alloy: create an R2 key that can only read `robot-loop`, add an S3-compatible bucket import on `raw/` in Alloy with the endpoint `https://<R2_ACCOUNT_ID>.r2.cloudflarestorage.com`, and check one attempt appears as one mission. Sign in to the `alloy` MCP server from `.mcp.json` and check its tools answer for that attempt.

## Owns

`pipeline/`, `scripts/cloudflare/`, `robot_loop/adapters/bundles.py` and `robot_loop/adapters/basin.py`, `robot_loop/cmd/query.py`, `robot_loop/cmd/replay_raw.py`, `robot_loop/cmd/upload_bundles.py`, `.agents/skills/failure-analysis/`. Open a pull request for each change, mark it ready and squash-merge it.

## Report

Row counts per table, and whether Alloy shows attempts as missions.
