#!/usr/bin/env bash
# Deploys the team site in site/public/ to the robot-loop-plan Worker.
set -euo pipefail
cd "$(dirname "$0")/.."
pipeline/node_modules/.bin/wrangler deploy --config site/wrangler.jsonc
