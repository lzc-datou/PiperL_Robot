#!/usr/bin/env bash
# Local-only D405 + RViz. Apply DDS settings inside the clean project environment.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$root"
profile="$root/scripts/task/visual_servo/config/local_rgbd.xml"
[[ -r "$profile" ]] || { echo "找不到 $profile" >&2; exit 1; }
case "${1:-}" in
  camera)
    shift
    set -- bash scripts/tools/handeye_calibration/session.sh camera \
      --camera-options scripts/task/aruco_board_visit/config/camera_options.yaml "$@" ;;
  real)
    shift
    set -- python scripts/task/visual_servo/run.py --mode real --effector-type d405_connector \
      --velocity-servo --predictive --record-trial --config scripts/task/visual_servo/config/combined_qp_real.yaml "$@" ;;
  sim-realistic)
    shift
    set -- python scripts/task/visual_servo/run.py "$@" --mode sim --effector-type d405_connector \
      --velocity-servo --predictive --record-trial --sim-input image --config scripts/task/visual_servo/config/sim_realistic.yaml ;;
  sim)
    shift
    set -- python scripts/task/visual_servo/run.py --mode sim --effector-type d405_connector \
      --velocity-servo --predictive --record-trial --sim-input image --config scripts/task/visual_servo/config/combined_qp_sim.yaml "$@" ;;
  *) echo "用法: $0 camera | sim | sim-realistic --handeye-dir <目录> | real --handeye-dir <目录> --tcp-file <档案>" >&2; exit 2 ;;
esac
exec bash scripts/piperl/run.sh env RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT FASTRTPS_DEFAULT_PROFILES_FILE="$profile" "$@"
