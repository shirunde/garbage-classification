#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
py=/root/miniconda3/envs/ros-arm-env/bin/python
if [[ ! -x "$py" ]]; then py=python3; fi
if [[ " $* " != *" --grid "* && " $* " != *" --help "* ]]; then
  source /usr/local/Ascend/ascend-toolkit/set_env.sh
fi
export PYTHONPATH="/root/robot_arm_dependency/0.py_install:${PYTHONPATH:-}"
if [[ " $* " == *" --grid "* || " $* " == *" --help "* ]]; then
  exec "$py" "$root/scripts/run_qst_sort.py" "$@"
fi
exec flock -n -E 73 /run/lock/garbage-sort.lock "$py" "$root/scripts/run_qst_sort.py" "$@"
