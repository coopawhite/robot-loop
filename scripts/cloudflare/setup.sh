#!/usr/bin/env bash
# Builds the Cloudflare side of the telemetry pipeline in the signed-in Wrangler account.
#   scripts/cloudflare/setup.sh all       first-time setup: catalog, streams, sinks, pipelines, queues, notification, deploy
#   scripts/cloudflare/setup.sh streams   recreates the streams from pipeline/schemas/, then their sinks and pipelines
#   scripts/cloudflare/setup.sh sinks     drops the robot.* tables, then recreates the sinks and pipelines that make them again
set -euo pipefail
cd "$(dirname "$0")/../.."
set -a; . ./.env; set +a
W=pipeline/node_modules/.bin/wrangler
TABLES=(episodes frames labels reviews)

streams() {
  $W basin catalog enable robot-loop || true
  for t in "${TABLES[@]}"; do
    $W basin pipelines delete "robot_${t}_pipeline" --force 2>/dev/null || true
    $W basin pipelines sinks delete "robot_${t}_sink" --force 2>/dev/null || true
    old=$($W basin pipelines streams list 2>/dev/null | awk -v n="robot_${t}_stream" '$2 == n {print $4}')
    [ -n "$old" ] && $W basin pipelines streams delete "$old" --force
    $W basin pipelines streams create "robot_${t}_stream" --schema-file "pipeline/schemas/$t.json" --http-enabled false
  done
  echo "Put the new stream ids into pipeline/wrangler.jsonc, then deploy the Worker"
}

drop_tables() {
  local base="https://catalog.cloudflarestorage.com/$R2_ACCOUNT_ID/robot-loop/v1" auth="Authorization: Bearer $WRANGLER_BASIN_SQL_AUTH_TOKEN" prefix
  prefix=$(curl -fsS -H "$auth" "$base/config?warehouse=${R2_ACCOUNT_ID}_robot-loop" | python3 -c 'import json, sys; print(json.load(sys.stdin)["overrides"]["prefix"])')
  for t in "${TABLES[@]}"; do
    curl -sS -o /dev/null -w "drop robot.$t: %{http_code}\n" -X DELETE -H "$auth" "$base/$prefix/namespaces/robot/tables/$t?purgeRequested=true"
  done
}

sinks() {
  for t in "${TABLES[@]}"; do
    $W basin pipelines delete "robot_${t}_pipeline" --force 2>/dev/null || true
    $W basin pipelines sinks delete "robot_${t}_sink" --force 2>/dev/null || true
  done
  # A catalog sink refuses a table that exists, and makes the table itself.
  drop_tables
  for t in "${TABLES[@]}"; do
    $W basin pipelines sinks create "robot_${t}_sink" --type r2-data-catalog --bucket robot-loop \
      --namespace robot --table "$t" --roll-interval 60 --catalog-token "$WRANGLER_BASIN_SQL_AUTH_TOKEN"
    $W basin pipelines create "robot_${t}_pipeline" --sql "INSERT INTO robot_${t}_sink SELECT * FROM robot_${t}_stream"
  done
}

queues() {
  $W queues create robot-loop-episodes
  $W queues create robot-loop-episodes-dlq
  $W r2 bucket notification create robot-loop --event-type object-create --queue robot-loop-episodes \
    --prefix raw/ --suffix manifest.json --description "episode bundles"
}

case "${1:-}" in
  all) streams; sinks; queues; echo "Deploy with: cd pipeline && pnpm exec wrangler deploy" ;;
  streams) streams; sinks; echo "Then deploy the Worker and rebuild the tables with replay_raw" ;;
  sinks) sinks; echo "Rebuild the tables with: uv run --env-file .env python -m robot_loop.cmd.replay_raw" ;;
  *) echo "usage: $0 all|streams|sinks" >&2; exit 2 ;;
esac
