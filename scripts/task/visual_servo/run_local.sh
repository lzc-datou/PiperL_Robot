#!/usr/bin/env bash
# Local-only D405 + RViz. Apply DDS settings inside the clean project environment.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$root"
profile="$root/scripts/task/visual_servo/config/local_rgbd.xml"
[[ -r "$profile" ]] || { echo "找不到 $profile" >&2; exit 1; }
threads=()
if [[ "${1:-}" == real-movej || "${1:-}" == *-pnp || "${1:-}" == sim-pnp-slow || "${1:-}" == ideal-movej ]]; then
  threads=(OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1)
fi
case "${1:-}" in
  camera)
    shift
    set -- bash scripts/tools/handeye_calibration/session.sh camera \
      --camera-options scripts/task/aruco_board_visit/config/camera_options.yaml "$@" ;;
  camera-pnp)
    shift
    set -- python -m scripts.task.visual_servo.camera_pnp "$@" ;;
  record-pnp|capture-pnp)
    camera=()
    if [[ "$1" == record-pnp ]]; then camera=(--start-camera); fi
    shift
    set -- python scripts/task/visual_servo/run.py "$@" --mode observe --observe-target aruco \
      --capture-pnp "${camera[@]}" --config scripts/task/visual_servo/config/pnp_real.yaml ;;
  replay-pnp)
    shift
    set -- python -m scripts.task.visual_servo.pnp_capture "$@" ;;
  observe-pnp)
    shift
    set -- python scripts/task/visual_servo/run.py "$@" --mode observe --observe-target aruco \
      --config scripts/task/visual_servo/config/pnp_real.yaml ;;
  real-movej)
    shift
    if [[ "${1:-}" == --sample-images ]]; then
      shift
      threads+=(PIPERL_SAMPLE_PNP=1)
      echo "本次跟踪启用无标注灰度 PNG 采样，最多 300 张，保存在会话目录 pnp_samples/。"
    fi
    if [[ $# == 6 && "${1:-}" == --predictor ]]; then
      set -- "${@:3}" "$1" "$2"
    fi
    if [[ ( $# != 4 && $# != 6 ) || "${1:-}" != --handeye-dir || "${3:-}" != --tcp-file ||
          ( $# == 6 && ( "$5" != --predictor || ! "$6" =~ ^(frame|metric)$ ) ) ]]; then
      echo "用法: $0 real-movej [--sample-images] --handeye-dir <目录> --tcp-file <档案> [--predictor frame|metric]" >&2
      exit 2
    fi
    set -- python scripts/task/visual_servo/run.py "$@" --mode real --effector-type d405_connector \
      --velocity-servo --predictive --record-trial --executor movej --movej-rate-hz 200 \
      --config scripts/task/visual_servo/config/movej_real.yaml ;;
  real-pnp)
    shift
    set -- python scripts/task/visual_servo/run.py "$@" --mode real --effector-type d405_connector \
      --velocity-servo --predictive --record-trial --config scripts/task/visual_servo/config/pnp_real.yaml ;;
  sim-pnp|sim-pnp-slow)
    config=pnp_sim.yaml
    if [[ "$1" == sim-pnp-slow ]]; then config=pnp_slow_sim.yaml; fi
    shift
    set -- python scripts/task/visual_servo/run.py "$@" --mode sim --effector-type d405_connector \
      --velocity-servo --predictive --record-trial --sim-input image --config "scripts/task/visual_servo/config/$config" ;;
  check-pnp)
    shift
    set -- python -m tests.visual_pnp_batch "$@" ;;
  ideal-pnp)
    shift
    set -- python -m tests.visual_pnp_ideal "$@" ;;
  ideal-movej)
    export PIPERL_ROS_DOMAIN_ID="${PIPERL_ROS_DOMAIN_ID:-95}"
    shift
    set -- python -m tests.visual_movej_ideal "$@" ;;
  real|real-low-latency)
    config=combined_qp_real.yaml
    if [[ "$1" == real-low-latency ]]; then config=low_latency_real.yaml; fi
    shift
    set -- python scripts/task/visual_servo/run.py --mode real --effector-type d405_connector \
      --velocity-servo --predictive --record-trial --config "scripts/task/visual_servo/config/$config" "$@" ;;
  sim-realistic)
    shift
    set -- python scripts/task/visual_servo/run.py "$@" --mode sim --effector-type d405_connector \
      --velocity-servo --predictive --record-trial --sim-input image --config scripts/task/visual_servo/config/sim_realistic.yaml ;;
  sim)
    shift
    set -- python scripts/task/visual_servo/run.py --mode sim --effector-type d405_connector \
      --velocity-servo --predictive --record-trial --sim-input image --config scripts/task/visual_servo/config/combined_qp_sim.yaml "$@" ;;
  *) echo "用法: $0 camera | camera-pnp [--exposure-ms MS | --exposure-2ms | --exposure-4ms | --short-exposure] [--gain N] [--dry-run] | observe-pnp | record-pnp | capture-pnp | replay-pnp <目录> | ideal-pnp | ideal-movej [--target-speed-mm-s 50..150 --cycles N --sim-path combined|sweep --source camera|marker|sampled|rgb] [--phase FRACTION] [--prediction hold|linear|polynomial] [--headless] | check-pnp | sim | {sim-realistic|sim-pnp-slow} [--executor movej|mit] | sim-pnp [--executor movej|mit] [--target-speed-mm-s 50..150 --sim-path combined|sweep] | {real|real-low-latency|real-pnp|real-movej} --handeye-dir <目录> --tcp-file <档案>" >&2; exit 2 ;;
esac
exec bash scripts/piperl/run.sh env RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  "${threads[@]}" \
  ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT FASTRTPS_DEFAULT_PROFILES_FILE="$profile" "$@"
