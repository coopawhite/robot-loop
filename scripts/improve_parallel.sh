#!/usr/bin/env bash
# Runs the closed loop with the claude and grok planners side by side, each on its own pretend arm, through your local CLIs.
# scripts/improve_parallel.sh [ROUNDS] [extra improve options...]; CLAUDE_OPTS and GROK_OPTS add options for one planner
set -euo pipefail
rounds="${1:-3}"
shift || true
for cli in claude grok; do
  command -v "$cli" >/dev/null 2>&1 || { echo "ERROR: $cli not on PATH" >&2; exit 1; }
done

pids=()
trap 'kill "${pids[@]}" 2>/dev/null || true' EXIT
port=18601
for planner in claude grok; do
  out="outputs/improve-$planner"
  mkdir -p "$out"
  python3 vendor/lr_mate_starter/python/fake_robot.py --port "$port" --speed 200 >>"$out/fake_robot.log" 2>&1 &
  pids+=($!)
  sleep 1
  UV_FROZEN=1 uv run python -m robot_loop.cmd.improve --planner "$planner" --address "127.0.0.1:$port" \
    --rounds "$rounds" --out "$out" "$@" $(if [ "$planner" = grok ]; then echo "${GROK_OPTS:-}"; else echo "${CLAUDE_OPTS:-}"; fi) \
    >>"$out/improve.log" 2>&1 &
  pids+=($!)
  echo "$planner: pretend arm on port $port, log in $out/improve.log"
  port=$((port + 1))
done

status=0
wait "${pids[1]}" || status=$?
wait "${pids[3]}" || status=$?
tail -n 2 outputs/improve-claude/improve.log outputs/improve-grok/improve.log || true
exit "$status"
