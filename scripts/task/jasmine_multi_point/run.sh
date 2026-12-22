#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../../.."
net=()
if [[ ${1:-} == sim ]]; then
  export PIPERL_ROS_DOMAIN_ID=95
  net=(ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/task/visual_servo/config/local_rgbd.xml")
else
  export PIPERL_ROS_DOMAIN_ID="${PIPERL_ROS_DOMAIN_ID:-43}"
fi
exec bash scripts/piperl/run.sh env RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  "${net[@]}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 \
  bash -ec 'source .deps/handeye_ws/install/realsense2_camera_msgs/share/realsense2_camera_msgs/local_setup.bash
  exec python -Bm scripts.task.jasmine_multi_point.run "$@"' jasmine_multi_point "$@"
