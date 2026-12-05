#!/usr/bin/env bash
# Builds the Cloudflare side of the telemetry pipeline in the signed-in Wrangler account.
#   scripts/cloudflare/setup.sh all       first-time setup: catalog, streams, sinks, pipelines, queues, notification, deploy
#   scripts/cloudflare/setup.sh streams   recreates the streams from pipeline/schemas/, then their sinks and pipelines
#   scripts/cloudflare/setup.sh sinks     recreates the sinks and pipelines, for example after the catalog token changes
set -euo pipefail
cd "$(dirname "$0")/../.."

load_env() {
  if [ -f .env ]; then
    while IFS= read -r line || [ -n "$line" ]; do
      case "$line" in
        ''|\#*) continue ;;
      esac
      key=${line%%=*}
      val=${line#*=}
      val=${val%\"}; val=${val#\"}; val=${val%\'}; val=${val#\'}
      if [ -n "$key" ] && [ -n "$val" ] && [ -z "${!key:-}" ]; then
        export "$key=$val"
      fi
    done < .env
  fi
  if [ -n "${R2_ACCOUNT_ID:-}" ] && [ -n "${R2_ACCESS_KEY_ID:-}" ] && [ -n "${R2_SECRET_ACCESS_KEY:-}" ] && [ -n "${R2_BUCKET:-}" ] && [ -n "${WRANGLER_BASIN_SQL_AUTH_TOKEN:-}" ]; then
    return
  fi
  if [ -z "${ROBOT_LOOP_FNOX:-}" ] && command -v fnox >/dev/null 2>&1; then
    export ROBOT_LOOP_FNOX=1
    exec fnox exec -- "$0" "$@"
  fi
}
load_env "$@"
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

sinks() {
  for t in "${TABLES[@]}"; do
    $W basin pipelines delete "robot_${t}_pipeline" --force 2>/dev/null || true
    $W basin pipelines sinks delete "robot_${t}_sink" --force 2>/dev/null || true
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
  streams) streams; sinks ;;
  sinks) sinks ;;
  *) echo "usage: $0 all|streams|sinks" >&2; exit 2 ;;
esac
