#!/usr/bin/env bash
# Tiny static server for the browser viz.
# Usage: ./scripts/serve.sh [port]
#   Default port 8765. Open http://localhost:<port>/ after start.

PORT="${1:-8765}"
DIR="$(cd "$(dirname "$0")/.." && pwd)/viz"

echo "serving $DIR  →  http://localhost:$PORT/"

if command -v python3 >/dev/null 2>&1; then
  cd "$DIR" && python3 -m http.server "$PORT"
elif command -v py >/dev/null 2>&1; then
  cd "$DIR" && py -m http.server "$PORT"
elif command -v node >/dev/null 2>&1; then
  cd "$DIR" && npx --yes serve . -l "$PORT"
else
  echo "Install python3 or node first."
  exit 1
fi
