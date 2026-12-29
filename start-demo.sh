#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
TARGET="$HERE/docs/index.html"
if command -v xdg-open >/dev/null 2>&1; then
  xdg-open "$TARGET"
elif command -v open >/dev/null 2>&1; then
  open "$TARGET"
else
  printf 'Open this file in your browser: %s\n' "$TARGET"
fi
