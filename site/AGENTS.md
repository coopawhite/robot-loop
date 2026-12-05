# site/

The team site, a Cloudflare Worker at https://robot-loop-plan.cooperjwhite0.workers.dev that serves the pages in `public/` and the measurements API.

| File | What it is | Who edits it |
|---|---|---|
| `worker.js` | The Worker: `GET` and `POST /api/measurements` and `/api/photos`, backed by the `robot-loop` bucket | The stream that needs a new measurement |
| `wrangler.jsonc` | The Worker's name, assets folder and R2 binding | Rarely |
| `deploy.sh` | Deploys the Worker with the wrangler in `pipeline/node_modules`; run `pnpm install` in `pipeline/` first | Rarely |
| `public/index.html` | The team's process for the day: who owns each step and the two hand-off messages | The orchestration agent |
| `public/plan.html` | The plan for the day | The orchestration agent |
| `public/onboarding.html` | How a new teammate sets up | The orchestration agent |
| `public/measure.html` | The form that collects the controller, sheet, stack spot, camera, block and rules measurements | The stream that needs a new measurement |
| `public/progress.html` | The progress page, with live GitHub counts per stream | The orchestration agent |
| `public/progress.json` | The stages, each stream's owner and its next step, which the progress page shows | The orchestration agent, when a stream's next step changes |
| `public/reliability.html` | The reliability page: the pitch chart, then brick kind, pick and place, failures, batches and pick error | Learning |
| `public/reliability.json` | The snapshot `report --json` writes, which the reliability page reads | Learning, by running `report --json` |
| `public/stack-chart.png` | The pitch chart `report --chart` writes, which the reliability page embeds | Learning, by running `report --chart` |
| `public/sitemap.xml` | The pages on the site | Whoever adds a page |

## Rules

- Deploy with `site/deploy.sh` after a change that should go live. `uv run --env-file .env python -m robot_loop.cmd.measurements` prints what the form saved.
- A change to the team process updates `public/index.html`, the root `AGENTS.md` and `docs/workstreams/README.md` together.
