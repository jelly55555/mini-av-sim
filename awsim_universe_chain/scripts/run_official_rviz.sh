#!/usr/bin/env bash
set -eo pipefail

# 官方 Autoware Universe + AWSIM + RViz 一键入口。
#
# 和 mini_av_sim/awsim_chain 的自研链路不同：这里启动的是外层 workspace 中
# 的官方 autoware_launch e2e_simulator.launch.xml，车辆接口、定位、感知、
# 规划、控制全部是 Autoware 官方节点；RViz 由该 launch 默认自带
# （rviz:=true，配置为 autoware.rviz）。
#
# 用法：
#   bash scripts/run_official_rviz.sh             # 启动 AWSIM + 官方链路 + RViz
#   bash scripts/run_official_rviz.sh --no-awsim  # 复用已经运行的 AWSIM
#   bash scripts/run_official_rviz.sh --check     # 只做环境/路径预检
#
# 前提：
#   - 必须在能访问 GPU 的桌面终端运行（Autoware 感知/TensorRT 需要 GPU）；
#   - 官方 Autoware Universe/Core workspace 已构建并安装；
#   - 已有 nishishinjuku_autoware_map 与 AWSIM v1.6.1。

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${ROOT}/scripts/official_env.sh"

START_AWSIM=1
CHECK_ONLY=0
while [ "$#" -gt 0 ]; do
  case "$1" in
    --no-awsim)
      START_AWSIM=0
      ;;
    --check)
      CHECK_ONLY=1
      ;;
    -h|--help)
      sed -n '1,28p' "${BASH_SOURCE[0]}"
      exit 0
      ;;
    *)
      echo "未知参数: $1" >&2
      echo "用法: $0 [--no-awsim] [--check]" >&2
      exit 2
      ;;
  esac
  shift
done

OUTER_WS="${AUTOWARE_UNIVERSE_WS}"
MAP_PATH="${MAP_PATH:-${AUTOWARE_UNIVERSE_MAP}}"
AWSIM_CONFIG="${AWSIM_CONFIG:-${ROOT}/config/awsim_config.json}"
AWSIM_RUN_HELPER="${AWSIM_RUN_HELPER:-${OUTER_WS}/tools/run_awsim.sh}"
AWSIM_BIN="${AWSIM_BIN:-${HOME}/AWSIM/awsim_labs_v1.6.1/awsim_labs.x86_64}"
ML_MODELS_DIR="${ML_MODELS_DIR:-${HOME}/autoware_data/ml_models}"
LOG_DIR="${ROOT}/results"
mkdir -p "${LOG_DIR}"

AWSIM_PID=""

cleanup() {
  if [ -n "${AWSIM_PID}" ] && kill -0 "${AWSIM_PID}" 2>/dev/null; then
    kill -TERM "${AWSIM_PID}" 2>/dev/null || true
    for _ in 1 2 3 4 5 6; do
      kill -0 "${AWSIM_PID}" 2>/dev/null || break
      sleep 0.5
    done
    kill -KILL "${AWSIM_PID}" 2>/dev/null || true
    wait "${AWSIM_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

usage_check() {
  echo "AWSIM Universe 官方链路预检"
  echo "  workspace: ${OUTER_WS}"
  echo "  map:       ${MAP_PATH}"
  echo "  AWSIM:     ${AWSIM_BIN}"
  echo "  DDS:       ROS_DOMAIN_ID=${ROS_DOMAIN_ID} RMW=${RMW_IMPLEMENTATION}"
  echo "             CYCLONEDDS_URI=${CYCLONEDDS_URI}"
}

check_prereqs() {
  local failed=0
  usage_check
  if command -v ros2 >/dev/null 2>&1; then
    echo "  ros2:      $(command -v ros2)"
  else
    echo "  [ERROR] 找不到 ros2" >&2
    failed=1
  fi
  if ros2 pkg prefix autoware_launch >/dev/null 2>&1; then
    echo "  autoware_launch: $(ros2 pkg prefix autoware_launch)"
  else
    echo "  [ERROR] 找不到 autoware_launch" >&2
    failed=1
  fi
  if command -v rviz2 >/dev/null 2>&1; then
    echo "  rviz2:     $(command -v rviz2)"
  else
    echo "  [ERROR] 找不到 rviz2" >&2
    failed=1
  fi
  local rviz_prefix
  rviz_prefix="$(ros2 pkg prefix autoware_launch 2>/dev/null || true)"
  if [ -n "${rviz_prefix}" ] && [ -f "${rviz_prefix}/share/autoware_launch/rviz/autoware.rviz" ]; then
    echo "  RViz config: ${rviz_prefix}/share/autoware_launch/rviz/autoware.rviz"
  else
    echo "  [ERROR] 找不到官方 autoware.rviz 配置" >&2
    failed=1
  fi
  if [ -f "${MAP_PATH}/lanelet2_map.osm" ] && [ -f "${MAP_PATH}/pointcloud_map.pcd" ]; then
    echo "  map files: lanelet2_map.osm + pointcloud_map.pcd OK"
  else
    echo "  [ERROR] 地图不完整: ${MAP_PATH}" >&2
    failed=1
  fi
  if [ -f "${AWSIM_CONFIG}" ]; then
    echo "  AWSIM config: ${AWSIM_CONFIG}"
  else
    echo "  [ERROR] 缺少 AWSIM 配置: ${AWSIM_CONFIG}" >&2
    failed=1
  fi
  if [ -f "${ROOT}/config/cyclonedds.xml" ]; then
    echo "  CycloneDDS config: ${ROOT}/config/cyclonedds.xml"
  else
    echo "  [ERROR] 缺少 CycloneDDS 配置" >&2
    failed=1
  fi
  if [ "${START_AWSIM}" -eq 1 ]; then
    if [ -f "${AWSIM_RUN_HELPER}" ] && [ -r "${AWSIM_RUN_HELPER}" ] && [ -x "${AWSIM_BIN}" ]; then
      echo "  AWSIM 启动器/二进制: OK"
    else
      echo "  [ERROR] 找不到 AWSIM 或官方启动器: ${AWSIM_RUN_HELPER}, ${AWSIM_BIN}" >&2
      failed=1
    fi
  fi
  if [ ! -d "${ML_MODELS_DIR}" ]; then
    echo "  [WARN] 未找到感知模型目录 ${ML_MODELS_DIR}；官方链路 perception=true 首次/TensorRT 需要模型" >&2
  fi
  if ! nvidia-smi -L >/dev/null 2>&1; then
    echo "  [WARN] 当前 shell 看不到 NVIDIA GPU；完整官方链路（TensorRT 感知）请在带 GPU 的桌面终端运行" >&2
  fi
  if [ "${failed}" -ne 0 ]; then
    return 1
  fi
  echo "预检通过（注意：这不验证 GPU/TensorRT 和完整感知链路）"
}

check_prereqs
if [ "${CHECK_ONLY}" -eq 1 ]; then
  exit 0
fi

# 清掉 ROS 2 daemon 缓存，否则切换 DDS/domain 后 topic list 可能还是旧图。
timeout 10 ros2 daemon stop >/dev/null 2>&1 || true

if [ "${START_AWSIM}" -eq 1 ]; then
  if pgrep -f "[a]wsim_labs.x86_64" >/dev/null 2>&1; then
    echo "已有 AWSIM 正在运行。请先关闭它，或用 --no-awsim 复用现有 AWSIM。" >&2
    exit 1
  fi
  echo "[official] 启动 AWSIM ..."
  AWSIM_CONFIG="${AWSIM_CONFIG}" bash "${AWSIM_RUN_HELPER}" \
    -logFile "${LOG_DIR}/awsim.log" \
    > "${LOG_DIR}/awsim_start.log" 2>&1 &
  AWSIM_PID=$!
else
  echo "[official] 使用当前已运行的 AWSIM（--no-awsim）"
fi

echo "[official] 等待 AWSIM /clock ..."
clock_ok=0
for _ in $(seq 1 45); do
  if timeout 3 ros2 topic echo --once /clock >/dev/null 2>&1; then
    clock_ok=1
    break
  fi
  if [ -n "${AWSIM_PID}" ] && ! kill -0 "${AWSIM_PID}" 2>/dev/null; then
    break
  fi
  sleep 2
done
if [ "${clock_ok}" -ne 1 ]; then
  echo "[official] 未检测到 AWSIM /clock。请检查 AWSIM、DDS 与 GPU；日志: ${LOG_DIR}/awsim_start.log" >&2
  exit 2
fi

if ! timeout 5 ros2 topic list 2>/dev/null | grep -qx "/sensing/lidar/top/pointcloud_raw_ex"; then
  echo "[official][WARN] 未看到 AWSIM 的 LiDAR 原始话题；官方定位/感知需要它，这通常意味着当前 shell 没有 GPU/CUDA。" >&2
fi

cat <<EOF
[official] 即将启动官方 Autoware Universe e2e_simulator（含 RViz）。
[official] RViz 会按官方 autoware.rviz 自动打开，rviz:=true。

接下来在 RViz 中：
  1. 等地图、点云、定位、感知数据加载；
  2. 用工具栏 "2D Goal Pose" 在车道中心线上点一个目标；
  3. 等 /planning/mission_planning/route 和 /planning/scenario_planning/trajectory 出现；
  4. 另开一个终端执行：
       source ${ROOT}/scripts/official_env.sh
       bash ${OUTER_WS}/tools/engage.sh
     车辆应开始行驶，AWSIM 窗口和 RViz 会同步显示。

RViz 显示的是 ROS 话题（地图/点云/定位/感知/规划/控制/系统），
不是 AWSIM 的 Unity 3D 画面；3D 画面仍在 AWSIM 窗口。
需要无 RViz 的自动验收时，可在另一终端用 tools/run_awsim_e2e.sh。
EOF

echo "[official] 启动 official e2e_simulator ..."
ros2 launch autoware_launch e2e_simulator.launch.xml \
  vehicle_model:=awsim_labs_vehicle \
  sensor_model:=awsim_labs_sensor_kit \
  map_path:="${MAP_PATH}" \
  launch_vehicle_interface:=true \
  perception:=true \
  enable_all_modules_auto_mode:=true \
  rviz:=true \
  2>&1 | tee "${LOG_DIR}/official_e2e_launch.log"
