# .github/

`workflows/dashboard.yml` collects public GitHub evidence and publishes `data.json` on the separate `dashboard-data` branch.

- Refresh on main pushes, issue/conversation-comment updates, PR state/head/label/assignee changes, a five-minute schedule and manual dispatch. Scheduled runs can be delayed by GitHub.
- Event-triggered collection always checks out trusted `main`. Never check out or execute a PR head in this write-token workflow, and never interpolate event bodies or titles into shell commands.
- Keep publishing serialized under `dashboard-snapshot`. Only the `publish` job needs repository write permission; it writes only the snapshot branch.
- Keep last-good data on collection failure and mark the workflow failed after publishing error health.
- Check workflow syntax and the collector tests when changing this workflow. Update the publishing contract in `docs/specs/dashboard.md` and `site/AGENTS.md` together.
