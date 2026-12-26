#!/usr/bin/env bash
set -euo pipefail

# 一键构建脚本（Homework-FSAC）
WS_DIR="/home/fyr/formula_racing/Homework-FSAC"
CONDA_ENV="/home/fyr/anaconda3/envs/ros_jazzy"

# 清理系统 ROS Humble 环境变量，避免与 conda ros_jazzy 冲突
unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH

export PATH="${CONDA_ENV}/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export CONDA_PREFIX="${CONDA_ENV}"

# 激活 RoboStack ROS2 Jazzy 环境
set +u
source "${CONDA_ENV}/etc/conda/activate.d/ros_activate.sh" 2>/dev/null || true
source "${CONDA_ENV}/setup.bash" 2>/dev/null || true
set -u

cd "${WS_DIR}"
echo "[build.sh] Building workspace in ${WS_DIR} using ${CONDA_ENV}..."
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "[build.sh] Build complete!"
