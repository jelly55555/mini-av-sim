#!/usr/bin/env bash
# 统一运行环境（由其他脚本 source，不直接执行）。
#
# 用途：
#   - 清掉当前 shell 里可能来自 Autoware 大工作区的 overlay，保证本工程
#     只依赖 /opt/ros/humble 与自己的 install；
#   - 把 ROS 日志、colcon 包缓存、matplotlib 缓存放到工程内可写目录。
#
# 为什么必须清 overlay：
#   本机同时装了大量 Autoware 包。若使用混合 AMENT_PREFIX_PATH，调试时很难
#   判断某个依赖到底来自自研工作区还是已有 Autoware 安装，端到端结果也
#   无法复现。本工程不需要 Autoware 运行时，只复用车辆资源和参数文件。

MINI_AV_SIM_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MINI_AV_SIM_ROOT="$(cd "${MINI_AV_SIM_SCRIPT_DIR}/.." && pwd)"

unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH
unset PYTHONPATH ROS_PACKAGE_PATH

source /opt/ros/humble/setup.bash

if [ -f "${MINI_AV_SIM_ROOT}/install/setup.bash" ]; then
  source "${MINI_AV_SIM_ROOT}/install/setup.bash"
else
  echo "[env.sh] install/setup.bash 不存在，请先执行 bash scripts/build.sh" >&2
  return 1 2>/dev/null || exit 1
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export ROS_HOME="${MINI_AV_SIM_ROOT}/.ros"
export ROS_LOG_DIR="${MINI_AV_SIM_ROOT}/.ros/log"
export MPLCONFIGDIR="${MINI_AV_SIM_ROOT}/.cache/matplotlib"
mkdir -p "${ROS_HOME}" "${ROS_LOG_DIR}" "${MPLCONFIGDIR}"

cd "${MINI_AV_SIM_ROOT}"
