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

Run `uv run pytest -q` and `uv run ruff check .`. Collector-only tests need no dependencies: `python3 -m unittest discover -s tests -p test_dashboard.py -v`.

On Linux with authenticated `gh`, run `python3 site/dashboard.py collect`, then `python3 site/dashboard.py serve --port 8765`. Open `http://127.0.0.1:8765/?source=local` to use the local snapshot. The server is loopback-only and serves only dashboard assets. Generated snapshots, locks and screenshots are ignored by git.

With Firefox installed, `python3 site/dashboard_browser_check.py` verifies rendering, safe text/links, filters, refresh persistence, failure retention, empty repositories and mobile overflow using a temporary server/profile.

## Live robot panel

The dashboard includes a read-only Three.js view of the measured LR Mate cell.
The bundled URDF and visual STL meshes come from
`vendor/lr_mate_starter/event_2026-12-05/cell/urdf/`; inferred cell/tool dimensions
remain inferred. The view applies the six measured FANUC pendant angles in
degrees, with `URDF J3 = FANUC J3 + FANUC J2`. The cup coordinate is forward
kinematics in FANUC WORLD, not an independent tool measurement. Blocks are not tracked.

The browser reads `GET /api/robot-state` once per second after each request
finishes (four-second timeout). This feed is independent of the GitHub snapshot.
The endpoint returns 204 until a publisher supplies a sample:

```json
{
  "version": 1,
  "source": "robot",
  "captured_at": "2026-12-05T05:00:00.000Z",
  "joints_deg": [0, 20, -20, 0, -70, 0]
}
```

`captured_at` is the actual controller-read completion time in UTC, never the
time an old reading is retransmitted. `joints_deg` is six finite numbers in
J1–J6 order, in the controller convention, each within ±720 degrees.
Capture times over one second ahead of the receiving clock are rejected.
The publisher should send a new reading about once per second, subject to
controller testing; this is a monitoring view, not a real-time control loop.

The Worker accepts `POST /api/robot-state` with
`Authorization: Bearer <ROBOT_TELEMETRY_TOKEN>`. A deployer provisions that
Worker secret and gives it only to the arm-side publisher, never the browser.
POST bodies are capped at 4096 bytes; samples older than 30 seconds, invalid
samples, duplicate/out-of-order timestamps and concurrent superseded writes are
refused. R2's conditional write protects the latest sample against racing uploads.
The Worker adds `received_at`. `live/robot-state.json` is an ephemeral latest-state
snapshot, not an episode archive; attempts, labels and reviews remain append-only.
GET is public and no-store; it exposes only these joint readings and timestamps.
It never accesses the robot controller.

With no reading, the model is explicitly labelled **reference pose** and numeric
readouts are empty. **Preview model** opts into clearly labelled synthetic motion,
and **Return to live** restores the measured pose or reference pose. No preview
sample is uploaded. Measured poses interpolate briefly between samples, freeze
after a feed failure or five seconds without a fresh capture, and keep a visible
age/stale/disconnected indicator. Invalid or older samples retain the last valid
pose. WebGL failure leaves numerical readings available. The browser pauses
fetching while hidden and rendering while hidden or offscreen.

Local `site/dashboard.py serve` returns 204 for telemetry and serves the model,
so the panel can be inspected with **Preview model** without hardware access.
All Three.js assets are pinned and served locally; provenance and the license
are in `site/public/dashboard/robot/`. Only Alastair's Claude at the arm laptop
may connect the real controller feed under the root instructions. The documented
read-only angle endpoint is `/KCL/show%20var%20$SCR_GRP[1].$MCH_ANG`; capture/parsing
and physical pose alignment must be verified there before claiming hardware live.

Checks: `node --experimental-default-type=module --test site/robot_state.test.mjs`
and `python3 site/robot_browser_check.py`, in addition to the dashboard checks.
