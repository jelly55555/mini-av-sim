#!/usr/bin/env bash
set -eo pipefail

# 构建自建 AWSIM 链路工作区。
# 依赖：
#   - /opt/ros/humble
#   - 外层 Autoware overlay：提供 autoware_vehicle_msgs / tier4_vehicle_msgs /
#     lanelet2 扩展（只作为接口和地图库）
#   - 主工程 mini_av_sim/install：提供 sim_core / sim_msgs

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAIN_ROOT="$(cd "${ROOT}/.." && pwd)"
cd "${ROOT}"

OUTER_OVERLAY="$HOME/autoware_core_ws/install"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH
unset PYTHONPATH ROS_PACKAGE_PATH
source /opt/ros/humble/setup.bash
source "${OUTER_OVERLAY}/setup.bash"
source "${MAIN_ROOT}/install/setup.bash"

colcon build --symlink-install "$@"
echo
echo "[awsim_chain/build.sh] 完成。先启动 AWSIM，再运行 bash scripts/run_chain.sh"
