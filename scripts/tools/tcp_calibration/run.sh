#!/usr/bin/env bash
set -euo pipefail
TOOL_DIR="$(cd -- "$(dirname -- "$BASH_SOURCE")" && pwd)"
PROJECT_ROOT="$(cd -- "$TOOL_DIR/../../.." && pwd)"
if [[ $# -gt 0 ]]; then
  case "$1" in
    solve|offset|-h|--help)
      exec bash "$PROJECT_ROOT/scripts/piperl/run.sh" --python-only \
        python -B -m scripts.tools.tcp_calibration "$@"
      ;;
  esac
fi
for argument in "$@"; do
  if [[ "$argument" == --offline ]]; then
    exec bash "$PROJECT_ROOT/scripts/piperl/run.sh" --python-only \
      python -B -m scripts.tools.tcp_calibration "$@"
  fi
done
exec bash "$PROJECT_ROOT/scripts/piperl/run.sh" python -B -m scripts.tools.tcp_calibration "$@"
