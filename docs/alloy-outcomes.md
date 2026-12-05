# Alloy delivery and outcome evidence

Upload acceptance, queryable recordings, and report coverage are separate checks.

## Deliver a full-arm simulation run

1. Check `uv run antioch scenario show RUN_ID --json` for a `bundles.tar.gz` artifact. `lrmate_batch` uses a single telemetry root; `rl_stack_eval` uses one root per policy. A summary result or a passing scenario check is not a recording.
2. Configure the team's R2 credentials and `ALLOY_API_KEY` through local fnox or the untracked `.env`. MCP browser sign-in lets the agent read Alloy and create reports; it does not supply the Python uploader's key.
3. Run `uv run python -m robot_loop.cmd.sync_sim RUN_ID --require-alloy`. It checks the Alloy key before downloading, preserves all policy rows, and counts a failure at either store as a failed bundle. Retry failed deliveries after correcting the cause. Existing complete Alloy uploads count as delivered.
4. In Alloy MCP, use `list_missions` with the exact `batch_id` values from the downloaded episode rows. Batch runs use `sim-RUN_ID`; RL evaluations use `sim-RUN_ID-POLICY` (for example `net_v4`). Paginate all results and compare distinct episode IDs, not the organisation-wide mission count.
5. For a missing episode, browse `sdk-uploads/robot-loop/EPISODE_ID/`. Both `metadata.json` and `episode.mcap` must exist. Check ingestion status when returned; an absent status is unknown. File presence without a queryable mission is an indexing gap, not an upload receipt for analysis.
6. If R2 has the complete source bundles, run `backfill_alloy --source sim --since DATE --dry-run`, then the same command without `--dry-run`. Recheck the exact IDs. This command requires both stores' credentials.

`runs/sim/<policy>/RUN_ID.jsonl` retains separate RL policy rows. R2 keys stay `raw/sim/<date>/<episode_id>/`, without a policy directory prefix. An archive with no bundles fails instead of reporting zero successful uploads.

`rl_train` saves fast-training `episodes.jsonl`, `curve.json` and policy artifacts, not full-arm telemetry bundles. Keep these with the run ID and source/model provenance. Its held-out results are step-placement shares; do not feed its training JSONL to the full-arm bundle importer or interpret it as a tower evaluation.

## Turn reports into decisions

For each finding in an Alloy report, keep this evidence row:

| Field | What belongs here |
|---|---|
| Report | Exact report ID and creation time; read the body, not only its title |
| Scope | Source, run/batch, policy, camera model, seed, task and level |
| Claim | One falsifiable finding |
| Evidence | Episode IDs and observed values; mark predicted geometry separately |
| Coverage | Requested recordings, available recordings, missing IDs and ingestion status |
| Confidence limits | Missing ground truth, image/telemetry disagreement, unknown runtime revision |
| Change | One proposed code or calibration change with its file/PR |
| Follow-up | Matched evaluation run, numerator/denominator and comparison against baseline |

Use the direct MCP report and storage tools for retrieval. Ask Alloy for judgement when a cause needs investigation, passing the report IDs, exact episode IDs, known gaps and the narrowly scoped question. Preserve its qualifications. A suggested cause does not become an operator label automatically.

Report complete towers / started towers separately from placed steps / attempted steps at each level. A level's denominator includes retries and only attempts that reached it. “Not reached” is not a zero-percent measurement; never multiply these conditional step rates into a tower rate. Keep unstack steps separate. Compare policies on matched camera models, layouts and seeds, and do not present simulated gains as real-arm verification.

## Audit snapshot: 5 December 2026

The [outcome report in Alloy](https://aus.usealloy.ai/reports/rpt_juz5JzC2hgQB) stores the recovered summary evidence, tower and level charts, and all 47 training-curve batches. [Issue #144](https://github.com/coopawhite/robot-loop/issues/144) tracks the audit and [#145](https://github.com/coopawhite/robot-loop/issues/145) tracks publishing credentials.

- The signed-in team organisation held 450 missions and five reports at the initial check. That count does not establish coverage of Sam's runs.
- The laptop's project loader found no usable R2, Basin or Alloy upload credentials. fnox was installed; its expected `~/.ssh/id_ed25519` identity was absent. No secret values were printed.
- All four exact policy-batch filters for full-arm run `3fa694ee3a11422498e2e5517f4b1c95` returned zero Alloy missions. Its Antioch manifest contains a log and Rerun artifact, but no episode archive. The original session was released; raw episode recovery is unproven. The earlier evaluation `088aea44aec2469eadcf5585aff966b5` and smoke `3c6cfe09b80146b7880e938c051fe244` also have no episode archive.
- Training run `d23a3c341da34e83800757463a1740b9` retains `episodes.jsonl`, `curve.json` and network artifacts in Antioch. Its training JSONL was recovered to `robot-loop/outputs/alloy-audit/d23a3c341da34e83800757463a1740b9/episodes.jsonl` on the laptop.
- The seed-7 evaluation measured RL v4 at **1/30 completed towers**, with stack-level step placements **28/30, 11/36, 4/11, 1/4**. v0 completed 0/30 towers. The trained network's fast test placed 207/300 steps versus 47/300 for baseline; that is not a 69% tower rate.
- Alloy report `rpt_hNz84ZPozaz4` examined two of eight requested v2 recordings. Its predicted support-relative landing errors were 12.35 mm for `05de3284be22469bbf7377db84fc7022` (not seated) and 4.22 mm for `04452be63d074791a3dd0f4b22f3e70a` (placed). The failed top was one 6.8 mm stud high. This supports investigating support-relative targeting and simulated seating mechanics; it does not prove the cause of the unavailable RL episodes. Its image mismatch and missing tilt evidence remain unresolved.

The report's summary data is now stored in Alloy. Historical missing MCAPs and credential-blocked uploads are not represented as delivered.
