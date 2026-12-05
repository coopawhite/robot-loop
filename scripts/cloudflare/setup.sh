#!/usr/bin/env bash
# Builds the Cloudflare side of the telemetry pipeline in the signed-in Wrangler account.
#   scripts/cloudflare/setup.sh all       first-time setup: catalog, streams, sinks, pipelines, queues, notification, deploy
#   scripts/cloudflare/setup.sh streams   recreates the streams from pipeline/schemas/, then their sinks and pipelines
#   scripts/cloudflare/setup.sh sinks     recreates the sinks and pipelines, which make the robot.* tables
# Each stops while a robot.* table exists, unless given --drop-tables, which purges the tables first.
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
W=${WRANGLER:-pipeline/node_modules/.bin/wrangler}
TABLES=(episodes frames labels reviews)

streams() {
  for t in "${TABLES[@]}"; do
    $W basin pipelines delete "robot_${t}_pipeline" --force 2>/dev/null || true
    $W basin pipelines sinks delete "robot_${t}_sink" --force 2>/dev/null || true
    old=$($W basin pipelines streams list 2>/dev/null | awk -v n="robot_${t}_stream" '$2 == n {print $4}')
    [ -n "$old" ] && $W basin pipelines streams delete "$old" --force
    $W basin pipelines streams create "robot_${t}_stream" --schema-file "pipeline/schemas/$t.json" --http-enabled false
  done
  echo "Put the new stream ids into pipeline/wrangler.jsonc, then deploy the Worker"
}

# Finds the robot.* tables, and stops before anything is deleted when it can't, or when they exist without --drop-tables.
preflight() {
  local base="https://catalog.cloudflarestorage.com/$R2_ACCOUNT_ID/robot-loop/v1" prefix body code
  $W basin catalog enable robot-loop || true
  AUTH="Authorization: Bearer $WRANGLER_BASIN_SQL_AUTH_TOKEN"
  prefix=$(curl -fsS -H "$AUTH" "$base/config?warehouse=${R2_ACCOUNT_ID}_robot-loop" | python3 -c 'import json, sys; print(json.load(sys.stdin)["overrides"]["prefix"])')
  CATALOG="$base/$prefix/namespaces/robot/tables"
  body=$(mktemp)
  code=$(curl -sS -o "$body" -w '%{http_code}' -H "$AUTH" "$CATALOG")
  case "$code" in
    200) FOUND=$(python3 -c 'import json, sys; print(" ".join(i["name"] for i in json.load(open(sys.argv[1]))["identifiers"]))' "$body") ;;
    404) FOUND="" ;;
    *) echo "Listing the robot.* tables failed with HTTP $code" >&2; exit 1 ;;
  esac
  rm -f "$body"
  if [ -n "$FOUND" ] && [ "$DROP" != yes ]; then
    echo "These robot.* tables exist: $FOUND. A catalog sink can't write to a table that exists." >&2
    echo "Rerun with --drop-tables to purge them, then rebuild them from R2 with replay_raw." >&2
    exit 1
  fi
}

drop_tables() {
  local t code
  for t in $FOUND; do
    code=$(curl -sS -o /dev/null -w '%{http_code}' -X DELETE -H "$AUTH" "$CATALOG/$t?purgeRequested=true")
    case "$code" in
      204|404) echo "dropped robot.$t" ;;
      *) echo "Dropping robot.$t failed with HTTP $code" >&2; exit 1 ;;
    esac
  done
}

sinks() {
  for t in "${TABLES[@]}"; do
    $W basin pipelines delete "robot_${t}_pipeline" --force 2>/dev/null || true
    $W basin pipelines sinks delete "robot_${t}_sink" --force 2>/dev/null || true
  done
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

REPLAY="uv run python -m robot_loop.cmd.replay_raw"
DROP=no
[ "${2:-}" = --drop-tables ] && DROP=yes
case "${1:-}" in
  all) preflight; streams; sinks; queues; echo "Deploy with: cd pipeline && pnpm exec wrangler deploy" ;;
  streams) preflight; streams; sinks; echo "Deploy the Worker, then rebuild the tables with: $REPLAY" ;;
  sinks) preflight; sinks; echo "Rebuild the tables with: $REPLAY" ;;
  *) echo "usage: $0 all|streams|sinks [--drop-tables]" >&2; exit 2 ;;
esac
