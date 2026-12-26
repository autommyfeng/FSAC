#!/usr/bin/env bash
set -euo pipefail

# 一键运行脚本（启动 Gazebo Harmonic GUI + 规划控制 + RViz2）
WS_DIR="/home/fyr/formula_racing/Homework-FSAC"
CONDA_SH="/home/fyr/anaconda3/etc/profile.d/conda.sh"

unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH

set +u
source "${CONDA_SH}"
conda activate ros_jazzy
source "${WS_DIR}/install/setup.bash"
set -u

# 解决 Ubuntu 22.04 (glibc 2.35) 与 conda-forge 新版 libsystemd.so.0 (removexattrat) 的符号冲突
if [ -f /lib/x86_64-linux-gnu/libsystemd.so.0 ]; then
  export LD_PRELOAD="/lib/x86_64-linux-gnu/libsystemd.so.0${LD_PRELOAD:+:$LD_PRELOAD}"
fi

cd "${WS_DIR}"
echo "[run.sh] Launching FSD Gazebo Harmonic + Autonomy + RViz2..."
exec ros2 launch fsd_autonomy fsd_sim.launch.py "$@"
