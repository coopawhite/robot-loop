# .github/

`workflows/dashboard.yml` collects public GitHub evidence and publishes `data.json` on the separate `dashboard-data` branch. `workflows/dashboard-pr-event.yml` signals PR activity without repository permissions.

- Refresh on main pushes, issue/conversation-comment updates, PR changes/reviews, a five-minute schedule and manual dispatch. Scheduled runs can be delayed by GitHub.
- PR events run only the no-permission notifier. Its completion triggers the publisher through `workflow_run`; fork workflows may need GitHub approval before they run.
- Event-triggered collection always checks out trusted `main`. Never check out or execute a PR head in the write-token publisher, interpolate event text into shell commands, or consume artifacts/code from the notifier.
- Keep publishing serialized under `dashboard-snapshot`. Only the `publish` job needs repository write permission; it writes only the snapshot branch.
- Use `collect --min-interval 300` to coalesce activity bursts. Attempts less than five minutes apart reuse the exact snapshot, including its health and timestamps; they make no collection API calls.
- Keep last-good data on collection failure and mark the workflow failed after publishing error health.
- Log only sanitized failure categories; never print API stderr or authentication output.
- Check workflow syntax and the collector tests when changing this workflow. Update the publishing contract in `docs/specs/dashboard.md` and `site/AGENTS.md` together.
