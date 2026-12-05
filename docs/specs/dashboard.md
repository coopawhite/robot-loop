# Shared roadmap and activity dashboard

The team UI is https://robot-loop-plan.cooperjwhite0.workers.dev/dashboard/, built from `site/public/dashboard/`. People and agents read it at session start and before hand-offs, alongside their stream's GitHub issues.

## Evidence

`site/dashboard.py` uses authenticated, read-only `gh api --method GET` requests against `coopawhite/robot-loop`. It paginates issues, PRs, comments and reviews; fetches open PR details/files; and reads remote main's ref metadata. It reads no robot, simulator, deployment or local credential files.

- All open issues and PRs are retained. Closed work updated within fourteen days appears in recent history; older roadmap-linked closed issues retain their details, and older linked PRs retain source links.
- Workstreams use curated issue anchors and `stream:*` labels. A new stream label on open work creates a card. PRs connect through a stream label or bare issue reference. Connections are advisory, and a record may appear in several streams.
- Open gates sort blocked-labelled issues first, then unassigned issues. Search and open/blocked/unassigned filters select whole workstreams and persist across refreshes.
- Explicit assignment, authorship, body mentions and inferred connections remain distinct. A merged PR or closed issue does not establish deployment, hardware verification or completed roadmap phases.
- Shared-file overlap is advisory, separate from GitHub-reported mergeability. Unknown mergeability stays unknown.
- Remote text is rendered as text; links accept only credential-free HTTPS GitHub URLs. No browser credentials are required.

## Snapshot and publishing

Agents read https://raw.githubusercontent.com/coopawhite/robot-loop/dashboard-data/data.json. The JSON envelope has `health` (`ok` or `error`), `last_attempt`, `last_success`, `error` and `data`. `data` contains `roadmap`, `issues`, `pulls`, `recent`, `comments`, `activity`, `overlaps`, `dependencies`, `blockers`, source counts and `main_sha`.

Each roadmap entry includes `id`, `title`, `goal`, proposed `phases`, conservative `state`, linked `issues`/`prs`, unresolved `open_issues`/`open_prs`, `closed_issues` and explicit open-issue `assignees`. Referenced open records are available in `data.issues` and `data.pulls`.

The `Dashboard snapshot` GitHub Actions workflow:

1. Checks out `main` and runs the collector tests.
2. Restores the previous snapshot from the separate `dashboard-data` branch when it exists.
3. Runs `collect --min-interval 300`. An attempt less than five minutes after the previous attempt reuses the unchanged snapshot and makes no collection API calls. Otherwise collection atomically writes a new snapshot. A collection failure keeps last-good data and timestamps and publishes an error envelope; a first-run failure publishes an empty/error envelope.
4. Commits only `data.json` on `dashboard-data`, using a job-scoped repository token. Collection failure is also reported as a failed workflow run.

Triggers are every push to `main`, issue changes, issue/PR conversation-comment changes, PR changes/reviews, a five-minute cron, and `gh workflow run dashboard.yml`. PR events run `Dashboard PR activity`, a no-permission workflow whose only step is `true`. Its completion triggers the publisher via `workflow_run`. The publisher checks out and executes only trusted `main`, never a PR head, notifier artifact or event-provided shell text. Snapshot-branch pushes do not trigger collection.

Runs are serialized; schedules can be delayed or disabled by GitHub, and fork PR workflows can require approval before running. The schedule and other repository events still collect those PRs and reviews. The browser refreshes every fifteen seconds and marks snapshots stale after fifteen minutes. It retains displayed data on fetch failure.

Activity bursts are coalesced to at most one full attempt per five minutes, including after a failure. A skipped run can succeed while preserving an earlier error envelope; use snapshot health and timestamps to determine data freshness. Errors expose only a sanitized HTTP/rate-limit category or exception type and fetch/build stage, never API stderr, response bodies or credentials.

To verify the PR event path, dispatch `gh workflow run dashboard-pr-event.yml`, then check for a successful publisher run whose event is `workflow_run` and an advancing snapshot timestamp.

For stale/error data, check the workflow runs before dispatching a refresh so an active collection is not duplicated. Verify a successful run actually advances `last_success` with `health: ok`. Raw GitHub's CDN can briefly lag a new branch commit; confirm the branch snapshot through GitHub's contents API before dispatching another collection for an apparently stale raw response. An external freshness watchdog may use this same procedure when the GitHub cron is delayed; it supplements the repository's event and scheduled triggers.

The UI is deployed with `site/deploy.sh` from reviewed `main`. It fetches the shared raw-GitHub snapshot; data refreshes do not redeploy the Cloudflare Worker. The dashboard path's headers permit that read while restricting scripts/styles to same-origin assets.

## Checks and local use

### Repository-fetched dashboard

With Python 3.12 and Git, run from the repository root:

```bash
git fetch origin +refs/heads/dashboard-data:refs/remotes/origin/dashboard-data
python3 site/dashboard.py local
```

Open `http://127.0.0.1:8765/` (or set `--port`). The local server reads `refs/remotes/origin/dashboard-data:data.json` on each request; the browser rereads it every fifteen seconds. It preserves the exact published health and timestamps, and serves only dashboard assets on loopback with no caching. A missing/unreadable snapshot returns a sanitized 503 with fetch guidance; a displayed snapshot is retained by the browser on request failure.

Normal clones fetch that branch with `git fetch origin`. Single-branch clones or restricted fetch refspecs must repeat the explicit command above. No hooks, worktree writes, collector, Cloudflare account, `gh` login or Python packages are required. The server makes no network calls; offline viewing works from the last fetched snapshot, with its original age/stale indication. Fetch imports the latest published evidence, not changes that the GitHub collector has not yet published. Pull `main` to update UI code; restart the server after Python code changes.

Partial clones must also download the snapshot blob while online: run `git show origin/dashboard-data:data.json` once after fetching. The server disables lazy fetching and Git transport access; missing blobs return 503 rather than contacting a promisor remote.

### Collector preview and checks

Run `uv run pytest -q` and `uv run ruff check .`. Collector-only tests need no dependencies: `python3 -m unittest discover -s tests -p test_dashboard.py -v`.

On Linux with authenticated `gh`, run `python3 site/dashboard.py collect`, then `python3 site/dashboard.py serve --port 8765`. Open `http://127.0.0.1:8765/?source=local` to use the local snapshot. The server is loopback-only and serves only dashboard assets. Generated snapshots, locks and screenshots are ignored by git.

With Firefox installed, `python3 site/dashboard_browser_check.py` verifies rendering, safe text/links, filters, refresh persistence, failure retention, empty repositories and mobile overflow using a temporary server/profile.
