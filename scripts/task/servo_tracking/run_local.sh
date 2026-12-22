#!/usr/bin/env bash
# Standalone simulation only. No camera, physical CAN or hardware mode.
set -euo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/../../.."
export PIPERL_ROS_DOMAIN_ID="${PIPERL_ROS_DOMAIN_ID:-97}"
case "${1:-}" in
  ideal-movej) cmd=(python -m scripts.task.servo_tracking.ideal_marker "${@:2}") ;;
  sim-mit) cmd=(python scripts/task/servo_tracking/run.py --mode sim --effector-type d405_connector
                --velocity-servo --predictive --task-space position-normal --nullspace) ;;
  *) echo "用法: $0 ideal-movej [--control-cpu N] | sim-mit" >&2; exit 2 ;;
esac
[[ $1 == ideal-movej || $# == 1 ]] || { echo '此仿真快捷入口不接受额外参数' >&2; exit 2; }
exec bash scripts/piperl/run.sh env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
  FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/task/visual_servo/config/local_rgbd.xml" "${cmd[@]}"
