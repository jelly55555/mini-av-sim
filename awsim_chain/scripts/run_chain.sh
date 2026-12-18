#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/awsim_env.sh"

# 每次重新启动规划/可视化链路都从空触发时间表开始，避免上一轮 actor 残留。
rm -f "${AWSIM_CHAIN_ACTOR_SCHEDULE}" "${AWSIM_CHAIN_ACTOR_SCHEDULE}.tmp"

# 只启动自研四节点 + 消息桥。AWSIM 需先在另一终端启动。
exec ros2 launch awsim_chain awsim_chain.launch.py "$@"
