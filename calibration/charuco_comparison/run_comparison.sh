#!/usr/bin/env bash
set -eo pipefail
comparison_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/zk-pac/ros2_pac_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
exec python3 "$comparison_dir/compare_node.py" "$@"
