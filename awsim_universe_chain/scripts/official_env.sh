#!/usr/bin/env bash
# 官方 Autoware Universe + AWSIM 链路的环境（被 wrapper 或用户终端 source）。
#
# 这一模式直接使用外层 Autoware Core/Universe/Launch 安装，不启动 mini_av_sim
# 的自研节点，也不使用主工程的 FastDDS/domain 77 运行环境。
#
# AWSIM 自带 CycloneDDS 0.9.1，因此必须：
#   - 两侧都使用 rmw_cyclonedds_cpp；
#   - 两侧 ROS_DOMAIN_ID 一致（本链路固定为 0）；
#   - 不要在本模式中 source mini_av_sim/scripts/env.sh（那会切换 FastDDS/domain 77）。

AWSIM_UNIVERSE_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export AWSIM_UNIVERSE_ROOT="$(cd "${AWSIM_UNIVERSE_SCRIPT_DIR}/.." && pwd)"
export AUTOWARE_UNIVERSE_WS="${AUTOWARE_UNIVERSE_WS:-$HOME/autoware_core_ws}"
export AUTOWARE_UNIVERSE_MAP="${AUTOWARE_UNIVERSE_MAP:-$HOME/autoware_map/nishishinjuku_autoware_map}"

# 清掉之前可能存在的 2D/AWSIM 自建链路或 FastDDS overlay，换成官方 Universe
# workspace 的安装环境。AWSIM 本体随后由外层 tools/run_awsim.sh 用干净环境启动。
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH
unset PYTHONPATH ROS_PACKAGE_PATH FASTDDS_BUILTIN_TRANSPORTS

source /opt/ros/humble/setup.bash

if [ ! -f "${AUTOWARE_UNIVERSE_WS}/install/setup.bash" ]; then
  echo "[official_env.sh] 找不到官方 Autoware 安装: ${AUTOWARE_UNIVERSE_WS}/install" >&2
  return 1 2>/dev/null || exit 1
fi
source "${AUTOWARE_UNIVERSE_WS}/install/setup.bash" 2>/dev/null

export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${AWSIM_UNIVERSE_ROOT}/config/cyclonedds.xml"
# 与主工程一样把 ROS 运行数据放回可写工作区。某些受限桌面/沙箱里
# $HOME/.ros 可能只读或不可写；官方 launch 的日志也需要可写目录。
export ROS_HOME="${AWSIM_UNIVERSE_ROOT}/.ros"
export ROS_LOG_DIR="${ROS_HOME}/log"
mkdir -p "${ROS_HOME}" "${ROS_LOG_DIR}"
