#!/usr/bin/env bash
set -euo pipefail

# 一键构建脚本（Homework-FSAC）
WS_DIR="/home/fyr/formula_racing/Homework-FSAC"
CONDA_SH="/home/fyr/anaconda3/etc/profile.d/conda.sh"

# 清理系统 ROS Humble 环境变量，避免与 conda ros_jazzy 冲突
unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH

set +u
source "${CONDA_SH}"
conda activate ros_jazzy
set -u

cd "${WS_DIR}"
echo "[build.sh] Building workspace in ${WS_DIR} using conda env ros_jazzy..."
# 兼容新版 setuptools (无 setup.py --uninstall)：重编前清理 Python 包旧安装缓存
rm -rf "${WS_DIR}/build/fsd_autonomy" "${WS_DIR}/install/fsd_autonomy"
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "[build.sh] Build complete!"
