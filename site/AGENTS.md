# site/

The team site, a Cloudflare Worker at https://robot-loop-plan.cooperjwhite0.workers.dev that serves the pages in `public/` and the measurements API.

| File | What it is | Who edits it |
|---|---|---|
| `worker.js` | The Worker: `GET` and `POST /api/measurements` and `/api/photos`, backed by the `robot-loop` bucket | The stream that needs a new measurement |
| `wrangler.jsonc` | The Worker's name, assets folder and R2 binding | Rarely |
| `deploy.sh` | Deploys the Worker with the wrangler in `pipeline/node_modules`; run `pnpm install` in `pipeline/` first | Rarely |
| `public/index.html` | The team's process for the day: who owns each step and the two hand-off messages | The orchestration agent |
| `public/pitch.html` | The pitch: the day in numbers, with every number inlined so it opens from disk; `docs/results.md` holds each number's source | The pitch stream |
| `public/plan.html` | The plan for the day | The orchestration agent |
| `public/onboarding.html` | How a new teammate sets up | The orchestration agent |
| `public/measure.html` | The form that collects the controller, sheet, stack spot, camera, block and rules measurements | The stream that needs a new measurement |
| `public/progress.html` | The progress page, with live GitHub counts per stream | The orchestration agent |
| `public/progress.json` | The stages, each stream's owner and its next step, which the progress page shows | The orchestration agent, when a stream's next step changes |
| `public/dashboard/` | The shared roadmap and activity UI at `/dashboard/` | The dashboard/pitch stream |
| `public/models.html` | Every policy version and its evaluations, from `public/models.json`, which `scripts/make_models_json.py` writes from the Versions table in `docs/results.md` and `policies/` | The pitch stream; rerun the script after a new version or evaluation |
| `public/timeline.html` | Every evaluation run across the day, the merges that moved it and the effort per hour, from `public/timeline.json`, which `scripts/make_timeline_json.py` writes from `docs/sim-runs.md`, `docs/rl-runs.md`, `gh` and Antioch | The pitch stream; rerun `uv run python -m scripts.make_timeline_json` after a new run |
| `public/_headers` | Response headers for the dashboard assets | The dashboard/pitch stream |
| `dashboard.py` | Read-only GitHub collector and local dashboard preview server | The dashboard/pitch stream |
| `dashboard_browser_check.py` | Optional real-Firefox desktop/mobile checks | The dashboard/pitch stream |

## Rules

- Deploy with `site/deploy.sh` after a change that should go live. `uv run python -m robot_loop.cmd.measurements` prints what the form saved.
- A change to the team process updates `public/index.html`, the root `AGENTS.md` and `docs/workstreams/README.md` together.

## Shared roadmap and activity

People use https://robot-loop-plan.cooperjwhite0.workers.dev/dashboard/. Agents can read https://raw.githubusercontent.com/coopawhite/robot-loop/dashboard-data/data.json and check `health`, `last_success`, `data.roadmap`, `data.issues` and `data.pulls`. The contract is `docs/specs/dashboard.md`.

- `.github/workflows/dashboard.yml` collects on main pushes, issue/conversation-comment updates, PR changes/reviews, a five-minute schedule and `gh workflow run dashboard.yml`. PR activity uses the no-permission `dashboard-pr-event.yml` notifier; its completion triggers collection via `workflow_run`. The publisher always executes trusted `main`, never consumes notifier artifacts/code, and publishes only `data.json` to the `dashboard-data` branch. No Cloudflare secret is needed for snapshot updates.
- Verify the PR notification path with `gh workflow run dashboard-pr-event.yml`, then check that its completion starts a successful `Dashboard snapshot` run with event `workflow_run`.
- If `last_success` is stale, check the workflow runs; dispatch a refresh only when none is already queued/running, then verify the public timestamp advances. The workflow remains serialized when activity produces several triggers.
- The workflow runs `collect --min-interval 300`: recent attempts are reused without API collection calls or timestamp changes. Errors report sanitized HTTP/rate-limit categories or a fetch/build failure type; raw API stderr is never published.
- Deploy UI changes from reviewed `main` with `site/deploy.sh`. Verify `/dashboard/`, its assets, and the linked JSON after deployment. The site link and the snapshot have independent deployment/collection timestamps.
- Keep generated `public/dashboard/data.json`, `.collect.lock` and `dashboard-preview.png` out of `main`. `public/.assetsignore` also excludes local snapshots and locks from deployment. Never put credentials in the browser or the published snapshot.
- Local Linux preview: `python3 site/dashboard.py collect`, then `python3 site/dashboard.py serve --port 8765`; open `http://127.0.0.1:8765/?source=local`.
- Cloudflare-independent local use: `git fetch origin +refs/heads/dashboard-data:refs/remotes/origin/dashboard-data`, then `python3 site/dashboard.py local`. Open `http://127.0.0.1:8765/`. This Python/Git-only mode reads the fetched ref on each browser refresh; it needs no `gh` login and makes no network requests itself. Normal `git fetch origin` updates the data; single-branch clones repeat the explicit fetch. Preserve the published health/timestamps, and never install Git hooks or rewrite the working tree to refresh it.
- In partial clones, first run `git show origin/dashboard-data:data.json` while online to download the blob. HTTP serving disables lazy fetch and Git transports; missing objects return 503.
- Checks: `uv run pytest -q`, `uv run ruff check .`, and optionally `python3 site/dashboard_browser_check.py` after collection when Firefox is installed. The browser check uses a temporary server/profile and saves `site/dashboard-preview.png`.
