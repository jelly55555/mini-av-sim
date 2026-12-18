#!/usr/bin/env bash
# 启动 AWSIM 本体（自建链路自己的场景配置）。
#
# 关键点和官方 run_awsim.sh 一致：
#   - AWSIM 自带 ROS2 For Unity，必须在没有 LD_LIBRARY_PATH/AMENT_PREFIX_PATH
#     的干净环境里运行，否则会被系统 ROS 库顶掉；
#   - 不带 --config 会停在 Loader；这里固定使用本链路的 awsim_config.json；
#   - 与自研节点统一 ROS_DOMAIN_ID=42、CycloneDDS。
#
# 自动软件渲染回退：本机没有可用 NVIDIA 驱动时，使用 Mesa lavapipe，
# 仅用于无 GPU 环境的回归验证；正常机器优先使用真实 GPU。

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export AWSIM_CHAIN_VISUAL_STATE="${ROOT}/results/awsim_visual_state.json"
BIN="${AWSIM_BIN:-$HOME/AWSIM/awsim_labs_v1.6.1/awsim_labs.x86_64}"
CONFIG="${AWSIM_CONFIG:-${ROOT}/config/awsim_config.json}"
LOG="${AWSIM_LOG_FILE:-${ROOT}/results/awsim_unity.log}"
CONFIG_LOAD_DELAY="${AWSIM_CONFIG_LOAD_DELAY_S:-3}"
RUN_CONFIG="${CONFIG}"

if [ ! -x "${BIN}" ]; then
  echo "找不到 AWSIM 可执行文件: ${BIN}（可用 AWSIM_BIN 覆盖）" >&2
  exit 1
fi
if [ ! -f "${CONFIG}" ]; then
  echo "找不到 AWSIM 配置: ${CONFIG}" >&2
  exit 1
fi
if [ ! -f "$(dirname "${BIN}")/awsim_labs_Data/Managed/AwsimChainBridge.dll" ]; then
  echo "[start_awsim] 警告: 未安装 AwsimChainBridge.dll；自研 3D 信号/车辆与 RViz 不会严格同步。" >&2
  echo "[start_awsim] 运行 bash ${ROOT}/unity_bridge/install.sh install 后重启 AWSIM。" >&2
fi
mkdir -p "$(dirname "${LOG}")"

export DISPLAY="${DISPLAY:-:0}"
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${ROOT}/config/cyclonedds.xml"

# AWSIM 的 `--config` 自动加载和 ros2-for-unity 初始化存在竞态：GPU 上场景
# 加载较快时，Publisher 创建可能抢在 ROS 2 初始化完成前，导致所有话题
# `topic name is invalid`、没有 /clock。这里用 FIFO 把配置读取推迟几秒；
# Loader 会阻塞在 File.ReadAllText 上，等 ros2-for-unity 初始化完成后再
# 加载场景。设为 0 可关闭。FIFO 由后台写端读取原始配置文件后写入。
if [ "${CONFIG_LOAD_DELAY}" != "0" ]; then
  FIFO_DIR="$(mktemp -d /tmp/awsim_config.XXXXXX 2>/dev/null || true)"
  if [ -n "${FIFO_DIR}" ] && mkfifo "${FIFO_DIR}/config.json" 2>/dev/null; then
    FIFO="${FIFO_DIR}/config.json"
    (
      sleep "${CONFIG_LOAD_DELAY}"
      timeout 30s sh -c 'cat "$1" > "$2"' sh "${CONFIG}" "${FIFO}"
      rm -rf "${FIFO_DIR}"
    ) &
    RUN_CONFIG="${FIFO}"
    echo "config load delay: ${CONFIG_LOAD_DELAY}s（FIFO 等待 ros2-for-unity 初始化）"
  else
    [ -n "${FIFO_DIR}" ] && rm -rf "${FIFO_DIR}"
    echo "[start_awsim] 配置 FIFO 创建失败，直接加载配置" >&2
  fi
fi

if [ "${AWSIM_USE_SOFTWARE:-auto}" != "0" ] && [ -z "${VK_ICD_FILENAMES:-}" ]; then
  if ! nvidia-smi -L >/dev/null 2>&1; then
    LVP_ICD="/usr/share/vulkan/icd.d/lvp_icd.x86_64.json"
    if [ -f "${LVP_ICD}" ]; then
      export VK_ICD_FILENAMES="${LVP_ICD}"
      echo "[start_awsim] NVIDIA 驱动不可用，回退到 Mesa lavapipe 软件 Vulkan" >&2
    fi
  fi
fi

echo "启动 AWSIM: ${BIN}"
echo "config: ${CONFIG}"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID} RMW=${RMW_IMPLEMENTATION} CYCLONEDDS_URI=${CYCLONEDDS_URI}"
echo "unity log: ${LOG}"

cd "$(dirname "${BIN}")" || exit 1
exec env -u LD_LIBRARY_PATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH \
  -u COLCON_PREFIX_PATH -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION \
  -u PYTHONPATH -u ROS_LOCALHOST_ONLY -u FASTDDS_BUILTIN_TRANSPORTS \
  "${BIN}" --config "${RUN_CONFIG}" -logFile "${LOG}" "$@"
