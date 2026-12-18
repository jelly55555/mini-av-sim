#!/usr/bin/env bash
set -eo pipefail

# 构建独立 colcon 工作区。只 source /opt/ros/humble，不 source 外层 Autoware
# 工作区，避免把本工程包与已有安装混在一起。
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"

unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH
unset PYTHONPATH ROS_PACKAGE_PATH CUDAToolkit_ROOT TINYXML2_LIBRARY
source /opt/ros/humble/setup.bash

colcon build --symlink-install "$@"
echo
echo "[build.sh] 完成。城市路网离线: bash scripts/run_urban_network.sh"
echo "[build.sh] 城市路网 ROS/RViz: bash scripts/run_urban_ros.sh"
