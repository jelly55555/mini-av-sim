#!/usr/bin/env bash
set -eo pipefail

# 自建 AWSIM 链路 + RViz 相机/地图显示（只显示，不接感知）。
#
# 行为：
#   1) 若已有 AWSIM 在 domain 42 发布 /clock，则复用；
#      否则启动本目录配置的 Shinjuku AWSIM，并等待 /clock；
#   2) 启动自建 planning/control/bridge；
#   3) 启动 RViz，加载 awsim_camera.rviz：相机图像 + Lanelet 地图/路线/自车。
#
# 相机图像话题来自当前 AWSIM 自车配置：
#   /sensing/camera/traffic_light/image_raw
# 图像不会进入自研规划/控制；不启动任何感知或 Autoware 任务节点。

source "$(dirname "${BASH_SOURCE[0]}")/awsim_env.sh"
ROOT="${AWSIM_CHAIN_ROOT}"
RESULTS="${ROOT}/results"
mkdir -p "${RESULTS}"
# 相机模式直接 launch，不经过 run_chain.sh；这里同样清掉上一轮触发时间表。
rm -f "${AWSIM_CHAIN_ACTOR_SCHEDULE}" "${AWSIM_CHAIN_ACTOR_SCHEDULE}.tmp"

AWSIM_PID=""

stop_awsim() {
  if [ -n "${AWSIM_PID}" ] && kill -0 "${AWSIM_PID}" 2>/dev/null; then
    kill -INT "${AWSIM_PID}" 2>/dev/null || true
    for _ in 1 2 3 4 5 6 7 8 9 10; do
      kill -0 "${AWSIM_PID}" 2>/dev/null || break
      sleep 0.5
    done
    kill -TERM "${AWSIM_PID}" 2>/dev/null || true
    wait "${AWSIM_PID}" 2>/dev/null || true
  fi
  AWSIM_PID=""
}

cleanup() {
  stop_awsim
}
trap cleanup EXIT

clock_alive() {
  timeout 3 ros2 topic echo --once /clock >/dev/null 2>&1
}

wait_for_clock() {
  local pid="$1"
  local unity_log="$2"
  local deadline=$((SECONDS + 120))
  while [ "${SECONDS}" -lt "${deadline}" ]; do
    if clock_alive; then
      return 0
    fi
    if ! kill -0 "${pid}" 2>/dev/null; then
      return 1
    fi
    if [ -f "${unity_log}" ] && grep -q 'topic name is invalid' "${unity_log}"; then
      echo "[chain/camera] 检测到 AWSIM 的 ROS publisher 初始化竞态（topic name is invalid）" >&2
      return 1
    fi
    sleep 2
  done
  return 1
}

if clock_alive; then
  echo "[chain/camera] 已有 AWSIM /clock，复用当前 AWSIM"
else
  clock_ready=0
  for attempt in 1 2; do
    rm -f "${RESULTS}/awsim_camera_unity.log" "${RESULTS}/awsim_camera_start.log"
    echo "[chain/camera] 启动 Shinjuku AWSIM ...（第 ${attempt}/2 次）"
    AWSIM_LOG_FILE="${RESULTS}/awsim_camera_unity.log" \
      bash "${ROOT}/scripts/start_awsim.sh" \
      > "${RESULTS}/awsim_camera_start.log" 2>&1 &
    AWSIM_PID=$!
    if wait_for_clock "${AWSIM_PID}" "${RESULTS}/awsim_camera_unity.log"; then
      clock_ready=1
      break
    fi
    echo "[chain/camera] AWSIM 第 ${attempt} 次未发布 /clock" >&2
    if [ -f "${RESULTS}/awsim_camera_unity.log" ]; then
      grep -n -m 3 -E 'topic name is invalid|RGLException' \
        "${RESULTS}/awsim_camera_unity.log" >&2 || true
    fi
    stop_awsim
    sleep 1
  done
  if [ "${clock_ready}" -ne 1 ]; then
    echo "[chain/camera] AWSIM 未发布 /clock，退出" >&2
    echo "[chain/camera] 可手动执行 bash scripts/start_awsim.sh 后重试本脚本；" >&2
    echo "[chain/camera] 若反复出现 topic name is invalid，请关闭其他 AWSIM 窗口并重试。" >&2
    exit 2
  fi
fi

echo "[chain/camera] 启动自研节点并打开 RViz（相机 + 地图/路线/自车）；按 Ctrl+C 退出"
ros2 launch awsim_chain awsim_chain.launch.py camera_view:=true "$@"
