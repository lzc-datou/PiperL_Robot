#!/usr/bin/env bash
# Read the D405 color topic only. The camera driver is started separately.
set -euo pipefail
cd "$(dirname "$0")/../../.."
export PIPERL_ROS_DOMAIN_ID="${PIPERL_ROS_DOMAIN_ID:-64}"
exec bash scripts/piperl/run.sh env -u PYTHONNOUSERSITE \
    YOLO_CONFIG_DIR="$PWD/outputs/jasmine/yolo" MPLCONFIGDIR="$PWD/outputs/jasmine/mpl" \
    XDG_CACHE_HOME="$PWD/outputs/jasmine/cache" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
    outputs/jasmine/venv/bin/python -Bm scripts.tools.monitoring.jasmine_view "$@"
