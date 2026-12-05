# Telemetry pipeline

Every finished attempt is published as a bundle in R2, and Cloudflare turns it into tables and an AI review. When `ALLOY_API_KEY` is set, the publisher sends one complete run recording to Alloy Storage. R2 is the source of truth and receives each bundle first. If R2 fails, the attempt is saved locally. A failure from Alloy is logged with the sink's name and never raised, so Alloy cannot block R2, the backfill or an attempt. The domain only calls `publish_telemetry`; everything after the upload runs in Cloudflare and Alloy.

```text
body finishes an attempt
  -> robot_loop.domain.bundle.publish_telemetry(sink, Telemetry(episode, images))
  -> R2 raw/<source>/<date>/<episode_id>/{episode.json, images/*.jpg, manifest.json}
  -> R2 event notification on manifest.json -> Queue robot-loop-episodes
  -> Worker robot-loop-pipeline (pipeline/)
       episode row  -> stream episodes -> Iceberg table robot.episodes
       one row per move -> stream frames -> Iceberg table robot.frames
       failures only: Workers AI review -> stream reviews -> Iceberg table robot.reviews
  -> agents and the trainer query with Basin SQL
```

Alloy receives `run.mcap` and `metadata.json` at a stable `robot-loop/run-<id>` path, derived from the source and `batch_id`. A batch is one arm invocation, one simulated policy's run, or one fake training or evaluation suite. The run clock spans the first recorded attempt through the last. The recording copies the original messages, including pictures and joint data, with their recorded timestamps. Its `/run/attempt` topic indexes each step by `episode_id`, `stack_id`, time, outcome and cause. The sidecar holds the batch, source, time bounds, attempt count and task and policy when uniform. Group failure counts by attempt events or use Basin.

R2 gets each attempt as it finishes. When a live command stops, it saves a `runs/<source>/run-<id>/run.json` inventory of every recorded attempt alongside the local bundles. A completed sim artifact supplies the inventory for sync. The publisher copies the inventory to R2 once every listed attempt manifest is present, then publishes the run to Alloy. Retry from the saved folder if R2 is missing a bundle. SDK and S3 requests use a 10-second timeout and at most two attempts. When retrying after an upload conflict, the publisher verifies the content of each existing file before reusing or repairing the recording.

On the real arm, `run_robot` hands each bundle to `Behind`, which on a background thread, in order, sends it to R2 and the run's local telemetry folder, or only to the folder when R2 fails, so the arm never waits on an upload. `run_robot` waits for every queued bundle before it closes the cameras and publishes the run. Pictures are never queued. [query.md](query.md) covers both readers.

## The bundle

An attempt's bundle sits under `raw/<source>/<date>/<episode_id>/`:

- `episode.json` is the attempt's row as `robot_loop.domain.log.to_line` writes it, including `batch_id`, `started_at`, `ended_at` and every move with its `sent_at` and `done_at`.
- `episode.mcap` is the same attempt as one MCAP recording, with the topics `/episode`, `/moves`, `/label` and `/camera/<name>`, and `episode_id` and `batch_id` in its metadata. The run publisher uses that MCAP as an input.
- `images/` holds before and after pictures named `<before|after>-<camera>.jpg`, 640 px wide. The real arm adds one picture per camera after each move, named `move<NN>-<camera>.jpg` with NN the move's number from 01, as in the plan the operator approves. The grip and the hold at the let-go height, the moves that lower or hold the gripping cup where the last move left it, are full size (1920 px), taken before the next move starts, so they show how far the plunger gives on the grip and where the held brick's bottom is before it is let go. A bundle without them is still complete, and the review still uses the `after` picture.
- `manifest.json` has `kind: "episode"`, lists the bundle's files, and is uploaded last. Its arrival is the signal that the bundle is complete.

A session recording from Alastair's kit sits under `raw/<source>/<date>/session-<HHMMSS>/`, by its local start time, as `session.mcap` and `metadata.json`. It has no `manifest.json`, so it never triggers the Worker and adds no table rows; `import_kit --upload` writes it and refuses to overwrite one that exists. Alloy receives the same two files at `robot-loop/<date>-session-<HHMMSS>`; the session's `metadata.json` has `recording: session`.

A later label is its own small bundle under `<episode_id>/labels/<labelled_at>/`, holding `label.json` and a manifest with `kind: "label"`. It never touches the attempt's files.

The sink is a port. `robot_loop/adapters/r2.py` uploads to R2 through its S3-compatible API, and `robot_loop/adapters/local.py` writes the same layout to a folder for tests and offline work.

## The tables

| Table | One row per | Holds |
|---|---|---|
| `robot.episodes` | attempt | the attempt's facts: batch, source, policy version, start and end times, block, target with its surface, pick correction, task, level, stack id, place correction with its press, the blocks seen after the moves, move count, pictures, MCAP and raw prefix |
| `robot.frames` | move | `frame_index`, `timestamp` in seconds from the start, `sent_at`, `done_at`, `observation_state`, `action`, `answer` and `next_done`, following LeRobot's column names |
| `robot.labels` | label | `outcome`, `reward`, `cause`, `labelled_by`, `labelled_at` and `note`; appended only, with the newest per attempt taken as true |
| `robot.reviews` | failed attempt | `suggested_cause`, `confidence`, `observations`, `other_issues`, `model` and `used_image` |

The attempt's own bundle writes its first label, which is the judge's or the operator's. Every later label adds a row, and nothing is ever updated. Readers take the newest label per attempt by `labelled_at`. The schemas are `pipeline/schemas/*.json`. A retried message can write a row twice, so readers also take one row per `episode_id` from `robot.episodes`.

## The review

The Worker sends a failed attempt's prompt and its after picture to the vision model (`VISION_MODEL`), or the prompt alone to the text model (`TEXT_MODEL`) when there is no picture. The model must pick `suggested_cause` from the cause list in `episode-log.md`, which keeps causes countable, and writes anything else it notices in free text in `observations` and `other_issues`. An answer outside the list becomes `unknown`. The review is a suggestion: the operator's label in `robot.episodes` always wins.

## Credentials

| Who | Needs | Where it lives |
|---|---|---|
| Laptops and Alastair's robot laptop | R2 access key for the bucket | `fnox.toml`. An optional `.env` fills a gap and is never committed; see `.env.example` |
| Laptops and Alastair's robot laptop | Alloy API key, when attempts should also land in Alloy | `ALLOY_API_KEY` in `fnox.toml`. Uploads go to `https://data.usealloy.ai` unless `ALLOY_DATA_URL` is set |
| Antioch scenarios | nothing; a batch saves its bundles as the run's artifact and `robot_loop/cmd/sync_sim.py` uploads them from a laptop | the laptop's fnox secrets |
| The Worker | nothing; it uses its R2, AI and stream bindings | `pipeline/wrangler.jsonc` |
| Agents querying tables | a token with Basin SQL read, Basin Catalog read and R2 read | `WRANGLER_BASIN_SQL_AUTH_TOKEN` in `fnox.toml` |
| The catalog sinks and `setup.sh` | a token with Pipelines, Workers R2 Data Catalog and Workers R2 Storage edit, which the sinks write the tables with and the script drops them with | `WRANGLER_BASIN_SQL_AUTH_TOKEN` in `fnox.toml` |
| Whoever deploys the Worker | a Wrangler login or token with Workers Scripts edit and Queues edit on the robot-loop account | their own Wrangler sign-in |

## Operating it

- `scripts/cloudflare/setup.sh all` builds everything in the signed-in Wrangler account. `scripts/cloudflare/setup.sh sinks` recreates the sinks and pipelines, which a change to the pipeline SQL or the catalog token needs because neither can be changed in place. `scripts/cloudflare/setup.sh streams` recreates the streams from `pipeline/schemas/` and then runs `sinks`; its new stream ids go into `pipeline/wrangler.jsonc` before the Worker deploys.
- A catalog sink makes its table and can't write to one that exists. So each of the three stops before deleting anything while a `robot.*` table exists, unless it is given `--drop-tables`, which purges all four tables. It also stops when it can't list the tables or a table fails to drop.
- R2 `raw/` is the source of truth. After a drop, `uv run python -m robot_loop.cmd.replay_raw` rebuilds every table by rewriting each manifest in place, and the distinct episodes per source in `robot.episodes` should match the episode manifests under R2 `raw/<source>/`, leaving out the `labels/` manifests. Reviews are written again by Workers AI, so their text changes.
- `uv run python -m robot_loop.cmd.upload_bundles FOLDER` uploads bundles saved locally to R2, keyed by their path below FOLDER, then assembles Alloy runs from that folder. It skips an existing R2 manifest and retries Alloy separately, so a complete run folder can be uploaded again without writing any row twice, and a label saved inside an attempt's folder goes up as its own bundle. It and `sync_sim` carry on past a failed bundle, print how many failed, and exit 1 when any did.
- `uv run python -m robot_loop.cmd.backfill_alloy --source sim` publishes completed R2 runs with saved inventories. `--since` selects runs with an attempt on or after that date, including the earlier attempts of a matching run. Historical bundles need a complete archive. Use `upload_bundles FOLDER --seal-complete` after confirming every attempt is in that archive. Historical attempts without a batch ID become individual recordings. Older bundles without an MCAP are encoded from their episode row and pictures. `--dry-run` builds the run recordings locally and skips upload. The command continues past failed runs and exits 1 if any failed.
- `pnpm --dir pipeline exec wrangler tail robot-loop-pipeline` shows the Worker processing each batch.

## Real attempts from the arm laptop

The arm laptop has no R2 or Alloy keys, so `run_robot` there saves every bundle under `runs/robot/telemetry/raw/robot/`. A run against the pretend controller saves under `raw/fake/` instead, because its address is a loopback one. Paul's laptop publishes them and trains the next real version:

1. Alastair, on the arm laptop in the robot-loop folder after a run: `python -m zipfile -c telemetry.zip runs\robot\telemetry`, then hands Paul the zip on a USB stick or as an attachment on the stack issue. Python's zip writes `/` paths, which macOS unzips correctly.
2. Paul, in robot-loop on `main`: `python3 -m zipfile -e ~/Downloads/telemetry.zip runs/arm/DATE`.
3. Publish it: `FNOX_AGE_KEY_FILE=~/.ssh/id_ed25519 fnox exec -- uv run python -m robot_loop.cmd.upload_bundles runs/arm/DATE/telemetry`. Each attempt lands in R2 under `raw/robot/<date>/<episode_id>/` with its manifest last, the Worker adds its rows, and Alloy gets its recording. Bundles already in R2 are skipped, so the whole folder can go up every time. If Alloy failed for any, `backfill_alloy --source robot --since DATE` sends them.
4. Train on v0 from real attempts alone: `FNOX_AGE_KEY_FILE=~/.ssh/id_ed25519 fnox exec -- uv run python -m robot_loop.cmd.train --from r2 --source robot --base policies/v0.json --since START`, with START the first run to keep. Its `trained_on` must list only `r2:robot`. On later rounds, `--base` is the newest version trained this way.
5. Open a pull request with the new `policies/vN.json`, after checking the number is free on `main` and in `gh pr list`, then name the version on the stack issue. The arm runs it only after it merges.

## Checks

- `pnpm test` in `pipeline/` covers the manifest filter, the row shapes and review parsing.
- A fake attempt published with `--publish r2` appears in `robot.episodes` within two roll intervals, and a failed one has a row in `robot.reviews`.
