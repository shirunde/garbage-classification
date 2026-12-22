#!/usr/bin/env bash
set -eo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
python_bin=/root/miniconda3/envs/ros-arm-env/bin/python
script="$project_dir/scripts/run_position_sort.py"

needs_ros=true
needs_camera=true
needs_lock=false
for arg in "$@"; do
  case "$arg" in
    --taught-calibration|--taught-calibration=*|--map-only) needs_ros=false ;;
    --pixel) needs_camera=false ;;
    --read-pose) needs_camera=false; needs_ros=false; needs_lock=true ;;
    --execute|--approach-only|--pick-only) needs_lock=true ;;
  esac
done
if $needs_camera; then
  source /usr/local/Ascend/ascend-toolkit/set_env.sh
fi
if $needs_ros; then
  source /opt/ros/humble/setup.bash
  source /root/ros2_robot_arm/ros2_ws/install/setup.bash
fi
export PYTHONPATH="/root/robot_arm_dependency/0.py_install:${PYTHONPATH:-}"
if $needs_lock; then
  exec flock -n -E 73 /run/lock/garbage-sort.lock "$python_bin" "$script" "$@"
fi
exec "$python_bin" "$script" "$@"
