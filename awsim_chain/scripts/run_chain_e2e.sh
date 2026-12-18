#!/usr/bin/env bash
set -eo pipefail

# 自建 AWSIM 链路端到端验收：
#   1) 用本链路自己的配置启动 AWSIM（不启动官方 Autoware）；
#   2) 启动自建 bridge / planning / control；
#   3) 用 chain_monitor 同时检查自研规划状态与 AWSIM 定位真值；
#   4) 结束进程并保存日志。
#
# 依赖：已执行 bash scripts/build.sh 和主工程 build。

source "$(dirname "${BASH_SOURCE[0]}")/awsim_env.sh"
ROOT="${AWSIM_CHAIN_ROOT}"
RESULTS="${ROOT}/results"
mkdir -p "${RESULTS}"

rm -f "${RESULTS}/awsim_unity.log" "${RESULTS}/awsim_start.log" \
  "${RESULTS}/chain.log" "${RESULTS}/chain_monitor.log" "${RESULTS}/awsim_trace.csv" \
  "${RESULTS}/awsim_visual_state.json" "${RESULTS}/awsim_visual_state.json.tmp" \
  "${RESULTS}/awsim_actor_schedule.json" "${RESULTS}/awsim_actor_schedule.json.tmp"

AWSIM_PID=""
CHAIN_PID=""

cleanup() {
  if [ -n "${CHAIN_PID}" ] && kill -0 "${CHAIN_PID}" 2>/dev/null; then
    kill -INT "${CHAIN_PID}" 2>/dev/null || true
    for _ in 1 2 3 4 5 6 7 8 9 10; do
      kill -0 "${CHAIN_PID}" 2>/dev/null || break
      sleep 0.5
    done
    kill -TERM "${CHAIN_PID}" 2>/dev/null || true
    wait "${CHAIN_PID}" 2>/dev/null || true
  fi
  if [ -n "${AWSIM_PID}" ] && kill -0 "${AWSIM_PID}" 2>/dev/null; then
    kill -TERM "${AWSIM_PID}" 2>/dev/null || true
    for _ in 1 2 3 4 5 6 7 8 9 10; do
      kill -0 "${AWSIM_PID}" 2>/dev/null || break
      sleep 0.5
    done
    kill -KILL "${AWSIM_PID}" 2>/dev/null || true
    wait "${AWSIM_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

echo "[chain/e2e] starting AWSIM with ${ROOT}/config/awsim_config.json"
AWSIM_LOG_FILE="${RESULTS}/awsim_unity.log" \
  bash "${ROOT}/scripts/start_awsim.sh" > "${RESULTS}/awsim_start.log" 2>&1 &
AWSIM_PID=$!

echo "[chain/e2e] waiting for AWSIM /clock ..."
clock_ready=0
for _ in $(seq 1 25); do
  if timeout 3 ros2 topic echo --once /clock >/dev/null 2>&1; then
    clock_ready=1
    break
  fi
  if ! kill -0 "${AWSIM_PID}" 2>/dev/null; then
    break
  fi
  sleep 2
done
if [ "${clock_ready}" -ne 1 ]; then
  echo "[chain/e2e] AWSIM did not publish /clock" >&2
  tail -30 "${RESULTS}/awsim_start.log" || true
  exit 2
fi
echo "[chain/e2e] AWSIM /clock is alive"

echo "[chain/e2e] starting self-built nodes ..."
bash "${ROOT}/scripts/run_chain.sh" > "${RESULTS}/chain.log" 2>&1 &
CHAIN_PID=$!
sleep 2

set +e
python3 "${ROOT}/tools/chain_monitor.py" --timeout 420 \
  --csv "${RESULTS}/awsim_trace.csv" \
  > "${RESULTS}/chain_monitor.log" 2>&1
RC=$?
set -e

cat "${RESULTS}/chain_monitor.log"
if [ "${RC}" -eq 0 ]; then
  sleep 0.5
  python3 "${ROOT}/tools/check_visual_bridge.py" \
    "${RESULTS}/chain.log" "${RESULTS}/awsim_unity.log" \
    "${ROOT}/src/awsim_chain/config/awsim_chain.yaml" || RC=$?
  python3 "${ROOT}/tools/check_perception.py" \
    "${RESULTS}/chain.log" || RC=$?
fi
if [ -s "${RESULTS}/awsim_trace.csv" ]; then
  python3 "${ROOT}/tools/plot_chain_run.py" \
    "${ROOT}/src/awsim_chain/config/awsim_chain.yaml" \
    "${RESULTS}/awsim_trace.csv" "${RESULTS}/awsim_chain_trace.png" || true
fi
cleanup
trap - EXIT

if [ "${RC}" -eq 0 ]; then
  echo "[chain/e2e] PASS"
else
  echo "[chain/e2e] FAIL (see ${RESULTS}/chain.log and ${RESULTS}/chain_monitor.log)" >&2
  tail -60 "${RESULTS}/chain.log" || true
fi
exit "${RC}"
