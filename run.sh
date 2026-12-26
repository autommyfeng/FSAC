#!/usr/bin/env bash
set -euo pipefail

# 一键运行脚本（启动 Gazebo Harmonic GUI + 规划控制 + RViz2）
WS_DIR="/home/fyr/formula_racing/Homework-FSAC"
CONDA_ENV="/home/fyr/anaconda3/envs/ros_jazzy"

unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH

export PATH="${CONDA_ENV}/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export CONDA_PREFIX="${CONDA_ENV}"

set +u
source "${CONDA_ENV}/etc/conda/activate.d/ros_activate.sh" 2>/dev/null || true
source "${CONDA_ENV}/setup.bash" 2>/dev/null || true
source "${WS_DIR}/install/setup.bash"
set -u

cd "${WS_DIR}"
echo "[run.sh] Launching FSD Gazebo + Autonomy + RViz2..."
exec ros2 launch fsd_autonomy fsd_sim.launch.py "$@"
