#!/usr/bin/env bash
# 自建 AWSIM 链路的运行环境（由其他脚本 source）。
#
# 与主工程 scripts/env.sh 的区别：
#   1) AWSIM v1.6.1 自带 ROS2 For Unity，官方实测推荐 CycloneDDS；
#   2) 本链路需要 Autoware 的消息定义（autoware_vehicle_msgs /
#      tier4_vehicle_msgs）做接口，因此 source 外层 Autoware overlay，
#      但只取接口，不启动任何官方任务节点；
#   3) 使用独立 ROS_DOMAIN_ID=42，避免和本机已有的官方 domain 0 图互相污染。
#
# 注意：这里只负责 ROS 侧；AWSIM 本体必须在不带 ROS 库环境的子进程启动，
# 由 start_awsim.sh 清环境后 exec。

AWSIM_CHAIN_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export AWSIM_CHAIN_ROOT="$(cd "${AWSIM_CHAIN_SCRIPT_DIR}/.." && pwd)"
export AWSIM_CHAIN_VISUAL_STATE="${AWSIM_CHAIN_ROOT}/results/awsim_visual_state.json"
export AWSIM_CHAIN_ACTOR_SCHEDULE="${AWSIM_CHAIN_ROOT}/results/awsim_actor_schedule.json"
AWSIM_ROOT_DIR="$(cd "${AWSIM_CHAIN_ROOT}/.." && pwd)"
OUTER_AUTOWARE_INSTALL="$HOME/autoware_core_ws/install"
MAIN_PROJECT_INSTALL="${AWSIM_ROOT_DIR}/install"

unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH
unset PYTHONPATH ROS_PACKAGE_PATH

source /opt/ros/humble/setup.bash

if [ ! -f "${OUTER_AUTOWARE_INSTALL}/setup.bash" ]; then
  echo "[awsim_env.sh] 缺少外层 Autoware overlay: ${OUTER_AUTOWARE_INSTALL}" >&2
  return 1 2>/dev/null || exit 1
fi
source "${OUTER_AUTOWARE_INSTALL}/setup.bash"

if [ ! -f "${MAIN_PROJECT_INSTALL}/setup.bash" ]; then
  echo "[awsim_env.sh] 缺少主工程 install。请先在 mini_av_sim 下执行 bash scripts/build.sh" >&2
  return 1 2>/dev/null || exit 1
fi
source "${MAIN_PROJECT_INSTALL}/setup.bash"

if [ -f "${AWSIM_CHAIN_ROOT}/install/setup.bash" ]; then
  source "${AWSIM_CHAIN_ROOT}/install/setup.bash"
fi

export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${AWSIM_CHAIN_ROOT}/config/cyclonedds.xml"
export ROS_HOME="${AWSIM_CHAIN_ROOT}/.ros"
export ROS_LOG_DIR="${AWSIM_CHAIN_ROOT}/.ros/log"
export MPLCONFIGDIR="${AWSIM_CHAIN_ROOT}/.cache/matplotlib"
mkdir -p "${ROS_HOME}" "${ROS_LOG_DIR}" "${MPLCONFIGDIR}"

cd "${AWSIM_CHAIN_ROOT}"
